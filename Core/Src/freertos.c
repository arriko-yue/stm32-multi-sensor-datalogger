/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : 多传感器数据记录仪 (M5: 采样间隔可调 + 实时串口 + 信息页)
  ******************************************************************************
  */
/* USER CODE END Header */

/*
 * ============================== 程序说明 ==============================
 * 这个文件是数据记录仪的主程序, 整体流程是:
 *   采集传感器 -> 显示到屏幕 -> 按 Play 录制进 W25Q64 -> 按 Menu 通过串口导出
 *
 * 【屏幕有4页, 用遥控器 Left / Right 切换】
 *   第0页: 温度 / 湿度 / 光强
 *   第1页: MPU6050 角度
 *   第2页: 超声波距离
 *   第3页: 系统信息(采样间隔 / Flash占用)
 *   屏幕最后一行: 录制状态(REC/STP) + 已存帧数(N) + 最后按的键
 *
 * 【遥控器按键】
 *   Left   = 上一页
 *   Right  = 下一页
 *   Play   = 开始/停止录制 (开始时会先清空旧数据, 绿灯亮)
 *   Return = 清空所有记录 (红灯闪一下)
 *   Menu   = 通过串口导出 CSV (115200, 板子PA9=TX  PA10=RX)
 *   +      = 采样更快 (10s -> 5s -> 2s -> 1s)
 *   -      = 采样更慢 (1s -> 2s -> 5s -> 10s)
 *   Test   = 打开/关闭"实时串口输出"(边测边看)
 *
 * 【遥控器按键上印的英文名(和上面的对应)】
 *   LEFT / RIGHT / PLAY / RETURN / MENU / TEST / + / - / POWER / 0~9
 *   屏幕右下角显示的两个字母, 就是最近按下的键的简写
 *
 * 【数据怎么流动】
 *   传感器 -> 变量 -> 录制时每 N 秒打包一帧 -> 存进 W25Q64 -> 导出时变成CSV文本
 *
 * 【Flash 怎么存】
 *   从地址0开始, 共64KB, 每4KB一个扇区; 写满后回到开头覆盖最旧的数据
 *   一帧20字节: 帧头2 + 序号2 + 时间4 + 温度2 + 湿度2 + 光强2 + 角度2 + 距离2 + 校验2
 *
 * 【硬件复用注意】
 *   PB9 同时是 W25Q64 的片选 和 超声波的 Trig 脚,
 *   所以"读距离"和"写Flash"不能同时进行(本程序是顺序执行, 不会冲突)
 * ======================================================================
 */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "event_groups.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "semphr.h"
#include "driver_dht11.h"
#include "driver_lcd.h"
#include "driver_mpu6050.h"
#include "driver_ultrasonic_sr04.h"
#include "driver_light_sensor.h"
#include "driver_ir_receiver.h"
#include "driver_spiflash_w25q64.h"
#include "driver_color_led.h"
#include "driver_passive_buzzer.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* 一帧记录 = 某个时刻所有传感器的数据 */
typedef struct
{
    uint16_t magic;      /* 帧头标记 0xA55A, 用来判断这帧是否有效 */
    uint16_t seq;        /* 序号, 每存一帧加1 */
    uint32_t tick_s;     /* 时间戳(本次录制开始后第几秒) */
    int16_t  temp;       /* 温度 */
    int16_t  hum;        /* 湿度 */
    uint16_t light;      /* 光强 */
    int16_t  angle;      /* MPU6050 角度 */
    uint16_t dist;       /* 超声波距离 */
    uint16_t crc;        /* 校验和 */} log_frame_t;

/* 编译期检查: 一帧必须正好20字节, 否则Flash里旧数据会读不出来 */
typedef char frame_size_check[(sizeof(log_frame_t) == 20) ? 1 : -1];/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define LOG_BASE        0                 /* 记录区从Flash 0地址开始 */
#define LOG_SIZE        (64 * 1024)       /* 用前64KB(16个扇区)存记录 */
#define SECTOR_SIZE     4096              /* W25Q64 一个扇区4KB */
#define FRAME_MAGIC     0xA55A            /* 帧头标记 */
#define PAGE_MAX        3                 /* 一共有4页(0~3) */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
extern UART_HandleTypeDef huart1;         /* 串口1, 用于导出数据到电脑 */

static SemaphoreHandle_t g_xI2CMutex;     /* I2C 互斥锁(MPU6050和屏幕共用I2C) */

static int g_page = 0;                    /* 当前显示页: 0=环境 1=角度 2=距离 3=信息 */

static uint32_t g_log_off = 0;            /* 下一条记录写到Flash的哪个位置 */
static uint32_t g_log_cnt = 0;            /* 已经记录了多少帧 */
static int      g_rec = 0;                /* 录制标志: 1=正在录 0=停止 */
static uint32_t g_tick_s = 0;             /* 本次录制开始后经过的秒数 */

static uint32_t g_period_s = 1;           /* 采样间隔(秒): 1/2/5/10 可调 */
static int      g_rt = 0;                 /* 实时串口输出开关: 1=开 0=关 */
/* USER CODE END Variables */

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 512 * 4,                  /* 栈给足, 防止溢出导致显示异常 */
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void GetI2C(void) { xSemaphoreTake(g_xI2CMutex, portMAX_DELAY); }
void PutI2C(void) { xSemaphoreGive(g_xI2CMutex); }

/* ---------- 串口小工具(不依赖 printf, Keil 和 CubeIDE 都能用) ---------- */
static void uart_putc(char c)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)&c, 1, 100);
}

static void uart_puts(const char *s)
{
    while (*s) uart_putc(*s++);
}

static void uart_put_int(int32_t v)
{
    char buf[12];
    int i = 0;
    uint32_t u;

    if (v < 0) { uart_putc('-'); u = (uint32_t)(0 - v); }
    else       { u = (uint32_t)v; }

    do { buf[i++] = (char)('0' + (u % 10)); u /= 10; } while (u);
    while (i) uart_putc(buf[--i]);
}

/* 计算校验和: 把一帧的字节全部加起来 */
static uint16_t frame_crc(const uint8_t *p, uint32_t len)
{
    uint16_t s = 0;
    uint32_t i;
    for (i = 0; i < len; i++) s += p[i];
    return s;
}

/* 把一帧数据写进 W25Q64; 写满后回到开头覆盖(环形存储) */
static int log_write_frame(log_frame_t *f)
{
    uint8_t *buf = (uint8_t *)f;
    uint32_t in_sector = g_log_off % SECTOR_SIZE;

    /* 一帧不能跨两个扇区, 否则会写进还没擦除的区域 */
    if (in_sector + sizeof(log_frame_t) > SECTOR_SIZE)
        g_log_off += (SECTOR_SIZE - in_sector);

    if (g_log_off >= LOG_SIZE)
        g_log_off = 0;

    /* 每进入一个新扇区, 先擦除它(擦掉最旧的数据) */
    if ((g_log_off % SECTOR_SIZE) == 0)
    {
        if (W25Q64_Erase(LOG_BASE + g_log_off, SECTOR_SIZE) < 0) return -1;
    }

    /* 填好帧头、序号、校验和 */
    f->magic = FRAME_MAGIC;
    f->seq   = (uint16_t)g_log_cnt;
    f->crc   = frame_crc(buf, sizeof(log_frame_t) - 2);

    /* 写入Flash */
    if (W25Q64_Write(LOG_BASE + g_log_off, buf, sizeof(log_frame_t)) < 0)
        return -1;

    g_log_off += sizeof(log_frame_t);
    if (g_log_off >= LOG_SIZE) g_log_off = 0;
    g_log_cnt++;
    return 0;
}

/* 把Flash里的记录全部通过串口打印成 CSV */
static uint32_t export_csv(void)
{
    log_frame_t f;
    uint32_t off;
    uint32_t valid = 0;

    GetI2C();
    LCD_Clear();
    LCD_PrintString(0, 0, "Exporting...");
    PutI2C();

    uart_puts("\r\n# DATALOGGER CSV\r\n");
    /* 先打印表头, 电脑上保存成 .csv 后 Excel 能直接识别成表格 */
    uart_puts("tick_s,temp_C,hum_pct,light,angle,dist_mm\r\n");

    /* 从Flash开头逐帧扫描; 空区域读出来是0xFF, 校验不过会自动跳过 */
    for (off = 0; off + sizeof(log_frame_t) <= LOG_SIZE; off += sizeof(log_frame_t))
    {
        /* 读一帧, 校验帧头和校验和, 无效就跳过 */
        if (W25Q64_Read(LOG_BASE + off, (uint8_t *)&f, sizeof(log_frame_t)) < 0)
            break;
        if (f.magic != FRAME_MAGIC) continue;
        if (f.crc != frame_crc((uint8_t *)&f, sizeof(log_frame_t) - 2)) continue;

        /* 输出一行 CSV */
        /* 每行六列: 时间(秒), 温度, 湿度, 光强, 角度, 距离 */
        uart_put_int((int32_t)f.tick_s); uart_putc(',');
        uart_put_int(f.temp);            uart_putc(',');
        uart_put_int(f.hum);             uart_putc(',');
        uart_put_int(f.light);           uart_putc(',');
        uart_put_int(f.angle);           uart_putc(',');
        uart_put_int(f.dist);            uart_puts("\r\n");

        valid++;
    }

    uart_puts("# END frames=");
    uart_put_int((int32_t)valid);
    uart_puts("\r\n");

    GetI2C();
    LCD_Clear();
    LCD_PrintString(0, 0, "Export done");
    LCD_PrintString(0, 2, "Frames:");
    LCD_PrintSignedVal(8, 2, valid);
    PutI2C();

    osDelay(1500);       /* 让结果在屏幕上停留1.5秒, 方便看 */
    return valid;
}

/* 蜂鸣器"嘀"一声 */
static void short_beep(void)
{
    PassiveBuzzer_Set_Freq_Duty(2000, 50);
    PassiveBuzzer_Control(1);
    osDelay(60);
    PassiveBuzzer_Control(0);
}

/* 遥控键码 -> 两个字母的简称(屏幕窄, 放不下全名) */
static const char *key_short(uint32_t v)
{
    switch (v)
    {
    case IR_KEY_LEFT:  return "Lt";
    case IR_KEY_RIGHT: return "Rt";
    case IR_KEY_PLAY:  return "Pl";
    case IR_KEY_RETURN:return "Re";
    case IR_KEY_POWER: return "Pw";
    case IR_KEY_MENU:  return "Mn";
    case IR_KEY_ADD:   return "Ad";
    case IR_KEY_DEC:   return "Sb";
    case IR_KEY_TEST:  return "Ts";
    default:           return "--";
    }
}

/* 第0页: 温度 / 湿度 / 光强 */
static void show_env(int hum, int temp, uint32_t light)
{
    LCD_ClearLine(0, 0);
    LCD_PrintString(0, 0, "Env T/H/Light");
    LCD_ClearLine(0, 2);
    LCD_PrintString(0, 2, "T:");
    LCD_PrintSignedVal(2, 2, temp);
    LCD_PrintString(5, 2, "C");
    LCD_PrintString(7, 2, "H:");
    LCD_PrintSignedVal(9, 2, hum);
    LCD_PrintString(12, 2, "%");
    LCD_ClearLine(0, 4);
    LCD_PrintString(0, 4, "Light:");
    LCD_PrintSignedVal(6, 4, light);
}

/* 第1页: MPU6050 角度 */
static void show_angle(int32_t angle)
{
    LCD_ClearLine(0, 0);
    LCD_PrintString(0, 0, "MPU6050 Angle");
    LCD_ClearLine(0, 2);
    LCD_PrintString(0, 2, "AngleX:");
    LCD_PrintSignedVal(7, 2, angle);
    LCD_ClearLine(0, 4);
    LCD_PrintString(0, 4, "OK");
}

/* 第2页: 超声波距离 */
static void show_dist(uint32_t dist)
{
    LCD_ClearLine(0, 0);
    LCD_PrintString(0, 0, "SR04 Distance");
    LCD_ClearLine(0, 2);
    LCD_PrintString(0, 2, "Dist:");
    LCD_PrintSignedVal(5, 2, dist);
    LCD_PrintString(9, 2, "mm");
}

/* 第3页: 系统信息(采样间隔 / Flash占用 / 实时输出状态) */
static void show_info(void)
{
    /* Flash占用百分比 = 当前写入位置 / 记录区总大小 */
    uint32_t used_pct = (uint32_t)((uint64_t)g_log_off * 100 / LOG_SIZE);

    LCD_ClearLine(0, 0);
    LCD_PrintString(0, 0, "System Info");
    LCD_ClearLine(0, 2);
    LCD_PrintString(0, 2, "Period:");
    LCD_PrintSignedVal(7, 2, g_period_s);
    LCD_PrintString(9, 2, "s");
    LCD_ClearLine(0, 4);
    LCD_PrintString(0, 4, "Used:");
    LCD_PrintSignedVal(6, 4, used_pct);
    LCD_PrintString(9, 4, "%");
    LCD_PrintString(11, 4, g_rt ? "RT" : "--");
}

/* 屏幕最下面一行: 录制状态 + 已记录帧数 + 最后按的键 */
static void show_status(const char *k)
{
    LCD_ClearLine(0, 6);
    LCD_PrintString(0, 6, g_rec ? "REC" : "STP");
    LCD_PrintString(4, 6, "N:");
    LCD_PrintSignedVal(6, 6, g_log_cnt);
    LCD_PrintString(12, 6, k);
}
/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void MX_FREERTOS_Init(void);

/* FreeRTOS 初始化: 建锁、建任务 */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  g_xI2CMutex = xSemaphoreCreateMutex();
  MPU6050_Init();                        /* 必须先初始化, 它内部会创建队列 */
  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* USER CODE END RTOS_MUTEX */
  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* USER CODE END RTOS_SEMAPHORES */
  /* USER CODE BEGIN RTOS_TIMERS */
  /* USER CODE END RTOS_TIMERS */
  /* USER CODE BEGIN RTOS_QUEUES */
  /* USER CODE END RTOS_QUEUES */

  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* MPU6050 后台任务: 循环读数并放进队列 */
  xTaskCreate(MPU6050_Task, "MPU6050Task", 512, NULL, osPriorityNormal, NULL);
  /* USER CODE END RTOS_THREADS */
  /* USER CODE BEGIN RTOS_EVENTS */
  /* USER CODE END RTOS_EVENTS */
}

/* 主任务 */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  int hum = 0, temp = 0;
  uint32_t light = 0, dist = 0;
  int32_t angle = 0;
  struct mpu6050_data mpu;
  struct ir_data ir;
  log_frame_t f;
  const char *k = "--";                  /* 最后按下的键 */
  uint32_t last_sample = 0;              /* 上次记录的时间, 用于按周期存帧 */
  uint32_t last_rt = 0;                  /* 上次实时打印的时间 */
  uint32_t last_dht = 0;                 /* 上次读DHT11的时间(它最快1秒1次) */
  uint32_t last_disp = 0;                /* 上次刷新屏幕的时间 */
  /* 说明: last_sample 控制"多久存一帧", last_rt 控制"多久打印一次实时数据" */

  /* 初始化屏幕和各个传感器 */
  GetI2C();
  LCD_Init();
  LCD_Clear();
  PutI2C();
  DHT11_Init();
  LightSensor_Init();
  SR04_Init();
  IRReceiver_Init();
  W25Q64_Init();
  ColorLED_Init();
  ColorLED_Set(0);

  /* 记录从0开始 */
  g_log_off = 0;
  g_log_cnt = 0;
  g_rec = 0;

  /* 主循环: 一直重复做下面的事 */
  for(;;)
  {
    /* ---- 1. 处理遥控按键 ---- */
    while (xQueueReceive(GetQueueIR(), &ir, 0) == pdTRUE)
    {
        k = key_short(ir.val);

        if (ir.val == IR_KEY_LEFT)          /* Left: 上一页 */
        {
            if (g_page > 0) g_page--;
            LCD_Clear();
        }
        /* Right: 下一页 */
        else if (ir.val == IR_KEY_RIGHT)
        {
            if (g_page < PAGE_MAX) g_page++;
            LCD_Clear();
        }
        /* Play: 开始/停止录制 */
        else if (ir.val == IR_KEY_PLAY)
        {
            g_rec = !g_rec;
            if (g_rec)
            {
                /* 开始新一次录制: 先清空Flash里的旧记录, 避免导出时混入旧数据 */
                GetI2C();
                LCD_Clear();
                LCD_PrintString(0, 0, "New log...");
                PutI2C();

                g_log_off = 0;
                g_log_cnt = 0;
                g_tick_s  = 0;

                if (W25Q64_Erase(LOG_BASE, LOG_SIZE) < 0)
                {
                    /* 擦除失败(Flash坏/没焊): 放弃本次录制并提示 */
                    g_rec = 0;
                    ColorLED_Set(0xFF0000);
                    GetI2C();
                    LCD_Clear();
                    LCD_PrintString(0, 0, "Erase fail!");
                    PutI2C();
                }
                else
                {
                    last_sample = xTaskGetTickCount();
                    ColorLED_Set(0x00FF00);     /* 绿灯 = 正在录制 */
                    GetI2C();
                    LCD_Clear();
                    PutI2C();
                }
            }
            else
            {
                ColorLED_Set(0);            /* 灭灯 = 停止 */
            }
            short_beep();
        }
        /* Return: 清空所有记录 */
        else if (ir.val == IR_KEY_RETURN)
        {
            g_rec = 0;
            g_log_off = 0;
            g_log_cnt = 0;
            ColorLED_Set(0xFF0000);         /* 红灯提示 */
            if (W25Q64_Erase(LOG_BASE, LOG_SIZE) < 0)
            {
                GetI2C();
                LCD_Clear();
                LCD_PrintString(0, 0, "Erase fail!");
                PutI2C();
            }
            short_beep();
            osDelay(200);
            ColorLED_Set(0);
        }
        /* Menu: 通过串口导出 CSV 到电脑 */
        else if (ir.val == IR_KEY_MENU)
        {
            export_csv();
            short_beep();
        }
        /* + : 采样更快 (10 -> 5 -> 2 -> 1 秒) */
        else if (ir.val == IR_KEY_ADD)
        {
            if (g_period_s > 2)      g_period_s = (g_period_s == 10) ? 5 : 2;
            else                     g_period_s = 1;
            short_beep();
        }
        /* - : 采样更慢 (1 -> 2 -> 5 -> 10 秒) */
        else if (ir.val == IR_KEY_DEC)
        {
            if (g_period_s < 2)       g_period_s = 2;      /* 1 -> 2 */
            else if (g_period_s < 5)  g_period_s = 5;      /* 2 -> 5 */
            else                      g_period_s = 10;     /* 5 -> 10 (已经是10就不变) */
            short_beep();
        }
        /* Test: 开关实时串口输出 */
        else if (ir.val == IR_KEY_TEST)
        {
            g_rt = !g_rt;
            if (!g_rt) uart_puts("\r\n# RT OFF\r\n");
            else       uart_puts("\r\n# RT ON (1s)\r\n");
            short_beep();
        }
    }
    /* ---- 2. 读取各传感器最新值 ---- */
    /* DHT11 手册要求两次读取至少间隔1秒, 读太频繁会出错 */
    if (xTaskGetTickCount() - last_dht >= 1000)
    {
        last_dht = xTaskGetTickCount();
        DHT11_Read(&hum, &temp);        /* 读失败就保留上次的值 */
    }
    LightSensor_Read(&light);
    SR04_Read(&dist);    if (xQueueReceive(GetQueueMPU6050(), &mpu, 0) == pdTRUE) angle = mpu.angle_x;

    /* ---- 3. 实时串口输出: 每1秒打印一行当前读数 ---- */
    if (g_rt && (xTaskGetTickCount() - last_rt >= 1000))
    {
        last_rt = xTaskGetTickCount();
        /* 实时数据格式: RT,温度,湿度,光强,角度,距离 */
        uart_puts("RT,");
        uart_put_int(temp);  uart_putc(',');
        uart_put_int(hum);   uart_putc(',');
        uart_put_int(light); uart_putc(',');
        uart_put_int(angle); uart_putc(',');
        uart_put_int(dist);  uart_puts("\r\n");
    }

    /* ---- 4. 正在录制: 每满一个采样周期存一帧 ---- */
    if (g_rec && (xTaskGetTickCount() - last_sample >= g_period_s * 1000))
    {
        last_sample = xTaskGetTickCount();
        g_tick_s += g_period_s;

        /* 把当前所有传感器数据打包成一帧 */
        f.tick_s = g_tick_s;
        f.temp   = (int16_t)temp;
        f.hum    = (int16_t)hum;
        f.light  = (uint16_t)light;
        f.angle  = (int16_t)angle;
        f.dist   = (uint16_t)dist;

        /* 写失败就停止录制并亮红灯 */
        if (log_write_frame(&f) != 0)
        {
            ColorLED_Set(0xFF0000);
            g_rec = 0;
        }
    }
    /* ---- 5. 刷新屏幕 (每300ms一次, 减少闪烁; 加锁防止和MPU任务抢I2C) ---- */
    if (xTaskGetTickCount() - last_disp >= 300)
    {
        last_disp = xTaskGetTickCount();

        GetI2C();
        switch (g_page)
        {
        case 0: show_env(hum, temp, light); break;
        case 1: show_angle(angle);          break;
        case 2: show_dist(dist);            break;
        case 3: show_info();                break;
        }

        show_status(k);
        PutI2C();
    }
    osDelay(100);                        /* 每100ms循环一次 */
  }
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */
