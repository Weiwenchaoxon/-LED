/* 实验 1  |  CH32V307  |  六路流水灯
 * LED1 ~ LED6 分别接 PA0 ~ PA5，每路独立串联 330 欧姆电阻。
 * TIM6 默认每 500 ms 换灯。USART1 的 PA9 报告灯号，PA10 接收 1~4 和 H。
 */
#include "ch32v30x.h"
#include <stdio.h>

#define LED_COUNT        6U
#define LED_MASK         ((1U << LED_COUNT) - 1U)
#define LED_ACTIVE_HIGH  1   /* GPIO 接 LED 正极时为 1，低电平点亮时改为 0 */
#define TIMER_COUNTS     5000U  /* 固定 ARR = 4999，改变预分频值调速 */
#define RX_SIZE          64U  /* 可用 63 字节，保留一个空位区分队满和队空 */

static uint32_t tim_hz;
/* 接收中断写入，主循环取出。留一个空位区分队满与队空。 */
static volatile uint8_t rx_buf[RX_SIZE];
static volatile uint8_t rx_write, rx_read;
/* 上电后累计，发送 S 查询，不在接收中断中打印。 */
static volatile uint32_t rx_overruns;    /* 硬件过载事件数，不等于丢失字节数 */
static volatile uint32_t rx_bad_frames;  /* 帧错误、噪声或校验错误的累计次数 */
static volatile uint32_t rx_dropped;     /* 软件队列已满时丢弃的新字节数 */

static volatile uint16_t rx_last_ore;   /* 最近一次 ORE 清除前的状态寄存器 */
static volatile uint8_t rx_last_drop;   /* 软件队满时最近一次丢弃的字节 */

/* 仅中断修改灯号，主循环读取它来报告状态。0 对应 LED1。 */
static volatile uint8_t led_index = 0;

static void LED_Show(uint8_t index)
{
    /* BSHR 低 16 位置位，高 16 位复位。只修改 PA0 ~ PA5。 */
    uint32_t high = 1U << index;
#if !LED_ACTIVE_HIGH
    high = LED_MASK ^ high;
#endif
    GPIOA->BSHR = high | ((LED_MASK ^ high) << 16);
}

static void LED_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    LED_Show(0);  /* 先预置输出锁存器，再开启推挽输出 */
    gpio.GPIO_Pin = LED_MASK;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOA, &gpio);
}

static void USART1_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    USART_InitTypeDef uart = {0};
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    gpio.GPIO_Pin = GPIO_Pin_9;       /* TX */
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);
    gpio.GPIO_Pin = GPIO_Pin_10;      /* RX */
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &gpio);

    uart.USART_BaudRate = 115200;
    uart.USART_WordLength = USART_WordLength_8b;
    uart.USART_StopBits = USART_StopBits_1;
    uart.USART_Parity = USART_Parity_No;
    uart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    uart.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART1, &uart);
    USART_Cmd(USART1, ENABLE);

    NVIC_InitTypeDef irq = {0};
    irq.NVIC_IRQChannel = USART1_IRQn;
    irq.NVIC_IRQChannelPreemptionPriority = 2;
    irq.NVIC_IRQChannelSubPriority = 0;
    irq.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&irq);
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
}

void USART1_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));

void USART1_IRQHandler(void)
{
    /* 先读状态，再读数据，清除接收和错误标志。中断里不发送字符串。 */
    uint16_t status = USART1->STATR;
    uint16_t frame_errors = status & (USART_FLAG_FE | USART_FLAG_NE | USART_FLAG_PE);
    if (!(status & (USART_FLAG_RXNE | USART_FLAG_ORE)) && !frame_errors)
        return;

    /* 即使只有 ORE 也读一次数据清标志。各类错误分别计数，错误字节不入队。 */
    uint8_t ch = (uint8_t)USART_ReceiveData(USART1);
    if (status & USART_FLAG_ORE)
    {
        rx_last_ore = status;
        ++rx_overruns;
    }
    if (frame_errors)
        ++rx_bad_frames;
    if (!(status & USART_FLAG_RXNE) || (status & USART_FLAG_ORE) || frame_errors)
        return;

    if (ch == '\r' || ch == '\n')
        return;  /* 兼容串口助手自动追加的回车和换行 */

    uint8_t next = (rx_write + 1U) % RX_SIZE;
    if (next != rx_read)  /* 队满时丢弃新字节，不覆盖未处理的指令 */
    {
        rx_buf[rx_write] = ch;
        rx_write = next;
    }
    else
    {
        rx_last_drop = ch;
        ++rx_dropped;
    }
}

/* 周期 = (PSC + 1) * 5000 / TIM6时钟。先换算为 kHz 避免乘法溢出。 */
static uint16_t TIM6_Prescaler(uint16_t ms)
{
    return (tim_hz / 1000U) * ms / TIMER_COUNTS - 1U;
}

static void TIM6_Init(void)
{
    RCC_ClocksTypeDef clocks;
    TIM_TimeBaseInitTypeDef timer = {0};
    NVIC_InitTypeDef irq = {0};
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM6, ENABLE);
    RCC_GetClocksFreq(&clocks);

    /* APB1 分频系数大于 1 时，TIM6 输入时钟为 PCLK1 的两倍。 */
    tim_hz = clocks.PCLK1_Frequency;
    if (clocks.PCLK1_Frequency != clocks.HCLK_Frequency)
        tim_hz *= 2U;

    /* 默认 96 MHz / 9600 = 10 kHz，计满 5000 次即 500 ms。 */
    timer.TIM_Prescaler = TIM6_Prescaler(500U);
    timer.TIM_Period = TIMER_COUNTS - 1U;
    timer.TIM_CounterMode = TIM_CounterMode_Up;
    timer.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM6, &timer);

    /* 初始化会触发一次更新，清除标志后再开中断，保证首灯亮满一个周期。 */
    TIM_ClearITPendingBit(TIM6, TIM_IT_Update);
    TIM_ITConfig(TIM6, TIM_IT_Update, ENABLE);
    irq.NVIC_IRQChannel = TIM6_IRQn;
    irq.NVIC_IRQChannelPreemptionPriority = 1;
    irq.NVIC_IRQChannelSubPriority = 0;
    irq.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&irq);
    TIM_Cmd(TIM6, ENABLE);
}

void TIM6_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));

void TIM6_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM6, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(TIM6, TIM_IT_Update);
        led_index = (led_index + 1U) % LED_COUNT;
        LED_Show(led_index);
    }
}

/* 主循环负责发送，等待 TXE 期间仍可接收指令和切换灯光。 */
static void USART1_SendString(const char *line)
{
    for (const char *p = line; *p; ++p)
    {
        while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET) {}
        USART_SendData(USART1, *p);
    }
}

static void Report_LED(uint8_t index)
{
    char line[] = "LED1\r\n";
    line[3] = '1' + index;
    USART1_SendString(line);
}

static void Process_Command(uint8_t ch)
{
    /* 串口助手按文本发送，例如字符 '1' 的编码是 0x31。 */
    static const uint16_t periods[] = {1000, 500, 250, 100};
    static const char *const replies[] = {
        "OK 1000ms\r\n", "OK 500ms\r\n", "OK 250ms\r\n", "OK 100ms\r\n"
    };
    /* 只查看已入队的下一条指令，不改变读指针。 */
    uint8_t pending = (rx_write + RX_SIZE - rx_read) % RX_SIZE;
    uint8_t next = pending ? rx_buf[rx_read] : 0;

    if (ch >= '1' && ch <= '4')
    {
        uint8_t i = ch - '1';
        /* 本次亮灯时间保持完整，下次换灯时加载新分频值，不会跳灯。 */
        TIM_PrescalerConfig(TIM6, TIM6_Prescaler(periods[i]), TIM_PSCReloadMode_Update);
        /* 连续调速积压到半队列时，省略中间回执，优先处理后续指令。
           每条指令仍写入 PSC，连续调速的最后一条保留回执。 */
        if (pending >= RX_SIZE / 2U && next >= '1' && next <= '4')
            return;
        USART1_SendString(replies[i]);
    }
    else if (ch == 'S' || ch == 's')
    {
        /* 仅按需报告，不清零。SR、LAST 用十六进制，计数用十进制。 */
        char line[80];
        if (next == 'S' || next == 's')
            return;  /* 合并已积压的重复查询 */
        snprintf(line, sizeof(line), "ORE=%lu SR=%04X BAD=%lu DROP=%lu LAST=%02X\r\n",
                 (unsigned long)rx_overruns, (unsigned)rx_last_ore,
                 (unsigned long)rx_bad_frames, (unsigned long)rx_dropped,
                 (unsigned)rx_last_drop);
        USART1_SendString(line);
    }
    else if (ch == 'H' || ch == 'h')
    {
        static const char help[] = "1=1000ms  2=500ms(default)  3=250ms  4=100ms  H=help S=stats\r\n";
        /* 剩余空间不足以容纳发送期间的输入时，合并相邻的重复帮助。 */
        if (RX_SIZE - 1U - pending < sizeof(help) - 1U && (next == 'H' || next == 'h'))
            return;
        USART1_SendString(help);
    }
    else
    {
        USART1_SendString("Unknown command. Send H for help.\r\n");
    }
}

int main(void)
{
    uint8_t last = LED_COUNT;
    SystemCoreClockUpdate();
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    USART1_Init();
    LED_Init();
    TIM6_Init();

    for (;;)
    {
        /* 每轮处理一个字节，保留原来的灯号报告逻辑。 */
        if (rx_read != rx_write)
        {
            uint8_t ch = rx_buf[rx_read];
            rx_read = (rx_read + 1U) % RX_SIZE;
            Process_Command(ch);
        }

        uint8_t current = led_index;
        if (current != last)
        {
            Report_LED(current);
            last = current;
        }
    }
}
