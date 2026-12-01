/**********************(C) COPYRIGHT 2017 e-Design Co.,Ltd.*********************
 * FileName    : Analyze.c
 * Description : 协议分析
 * Author      : SNAKE 
 * History     :
*******************************************************************************/
#include "MyDefine.h"

u8  AnalyzeBuf[RECORD_DEPTH*2];
//            [0]:记录位置
//            [1]:MOSI分析数据
//            [2]:MISO分析数据

uc16 BaudRate[12] = { 48, 96, 144, 192, 384, 560, 576, 1152, 2304, 2500, 4608, 9216 }; // 缩小100倍的数据
u32  AnalyzeTime[RECORD_DEPTH/2];

/*******************************************************************************
 * FunctionName : SPI_AnalyzeFrame
 * Description  : SPI协议分析
*******************************************************************************/
void SPI_AnalyzeFrame(void)
{
//  SPI_CS_POLAR, SPI_CLK_POLAR, SPI_CLK_PHASE, SPI_BIT_ORDER, SPI_WORD_SIZE, SPI_DATA_FORMAT

//  协议分析设置参数
    u8 CS_Polarity = gInputSubParam[IN_SPI][SPI_CS_POLAR];
    u8 CLK_Polarity = gInputSubParam[IN_SPI][SPI_CLK_POLAR];
    u8 CLK_Phase = gInputSubParam[IN_SPI][SPI_CLK_PHASE];
    u8 BIT_Order = gInputSubParam[IN_SPI][SPI_BIT_ORDER];
    u8 Word_Size = gInputSubParam[IN_SPI][SPI_WORD_SIZE];
//  u8 Data_Format = gInputSubParam[IN_SPI][SPI_DATA_FORMAT];

    u8 StartFlag = 0;
    u8 Status = 0;
    u8 SCK_Now = 0;
    u8 SCK_Last = 0;
    u8 SCK_Cnt = 0;
    u8 NextFlag = 0;
    u8 k = 0;

    u16 i = 0, j = 0;

    memset(AnalyzeBuf, 0, RECORD_DEPTH * 2);
    SCK_Last = CLK_Polarity;                               // 时钟缺省为CPOL设置值

    for(i = TRI_START_NUM; i < RECORD_DEPTH; i++)
    {
        Status = TransStatusData(i);                       // 4bit数据状态
        SCK_Now = (Status >> 2) & 0x01;                    // Bit2 SCK的当前状态
        if(((Status >> 3) & 0x01) == CS_Polarity)          // Bit3 CS位数据符合设置值
        {
//          数据开始位
            if((StartFlag == 0) && (SCK_Last == CLK_Polarity) && (SCK_Now != CLK_Polarity))
            {
                StartFlag = 1;
                gSamplBuf[4 * i] |= 0xC0;                  // 协议框开始

                if(CLK_Phase == 1)                         // 第二个跳变沿采样
                {
                    if(SCK_Now == CLK_Polarity)
                    {
                        AnalyzeBuf[j * 3 + 0] |= BIT_Order ? ((Status & 0x01) << k) : ((Status & 0x01) << (7 - k));
                        AnalyzeBuf[j * 3 + 1] |= BIT_Order ? (((Status >> 1) & 0x01) << k) : (((Status >> 1) & 0x01) << (7 - k));
                        if(k < 7) k++;
                    }
                }
                else                                       // 第一个跳变沿采样
                {
                    if(SCK_Now != CLK_Polarity)
                    {
                        AnalyzeBuf[j * 3 + 0] |= BIT_Order ? ((Status & 0x01) << k) : ((Status & 0x01) << (7 - k));
                        AnalyzeBuf[j * 3 + 1] |= BIT_Order ? (((Status >> 1) & 0x01) << k) : (((Status >> 1) & 0x01) << (7 - k));
                        if(k < 7) k++;
                    }
                }
                SCK_Cnt++;
            }
            else if(StartFlag == 1)
            {
                if(SCK_Now != SCK_Last)                    // SCK变化
                {
                    SCK_Cnt++;
                    if(CLK_Phase == 1)
                    {
                        if(SCK_Now == CLK_Polarity)
                        {
                            AnalyzeBuf[j * 3 + 0] |= BIT_Order ? ((Status & 0x01) << k) : ((Status & 0x01) << (7 - k));
                            AnalyzeBuf[j * 3 + 1] |= BIT_Order ? (((Status >> 1) & 0x01) << k) : (((Status >> 1) & 0x01) << (7 - k));
                            if(k < 7) k++;
                        }
                    }
                    else
                    {
                        if(SCK_Now != CLK_Polarity)
                        {
                            AnalyzeBuf[j * 3 + 0] |= BIT_Order ? ((Status & 0x01) << k) : ((Status & 0x01) << (7 - k));
                            AnalyzeBuf[j * 3 + 1] |= BIT_Order ? (((Status >> 1) & 0x01) << k) : (((Status >> 1) & 0x01) << (7 - k));
                            if(k < 7) k++;
                        }
                    }
                }
                if(SCK_Cnt < (Word_Size * 2))
                {
                    gSamplBuf[4 * i] |= 0xC0;
                }
                else
                {
                    NextFlag = 1;
                    StartFlag = 0;
                    SCK_Cnt = 0;
                    k = 0;
                    j++;
                }
            }
        }
        else
        {
            StartFlag = 0;
            SCK_Cnt = 0;
            k = 0;
            if(NextFlag == 0) j++;
            else NextFlag = 0;
        }
        SCK_Last = SCK_Now;                                // SCK的上一条状态
    }
}

/*******************************************************************************
 * FunctionName : IIC_AnalyzeFrame
 * Description  : I2C协议分析
*******************************************************************************/
void IIC_AnalyzeFrame(void)
{
    u8 SDA_Now = 1, SDA_Last = 1;
    u8 SCL_Now = 1, SCL_Last = 1;
    u8 StartFlag = 0;
    u8 All_Status = 0;
    u8 SCK_Status = 0;
    u8 Ack = 0;
    u8 k = 0;
    u8 n = 0;

    u16 i = 0;
    u16 j = 0;

    memset(AnalyzeBuf, 0, RECORD_DEPTH * 2);

    for(i = TRI_START_NUM; i < RECORD_DEPTH; i++)
    {
        SDA_Now = TransStatusData(i) & 0x01;               // 通道1为SDA
        SCL_Now = (TransStatusData(i) >> 1) & 0x01;        // 通道2为SCL
        if((k == 0) && (SCL_Now == 1) && (SCL_Last == 1) && (SDA_Last == 1) && (SDA_Now == 0))   // SCL为高时，SDA由高变低为start标识
        {
            All_Status = 1;
            StartFlag = 1;
        }
        if((Ack == 0) && (SCL_Now == 1) && (SCL_Last == 1) && (SDA_Last == 0) && (SDA_Now == 1)) // SCL为高时，SDA由低变高为stop标识
        {
            for(n = 1; n <= k; n++)
            {
                gSamplBuf[4 * (i - n)] &= 0xAF;            // 0x40位置零
            }
            All_Status = 0;
            k = 0;
            SCK_Status = 0;
        }
        if(All_Status == 1)
        {
            if(SCL_Now ^ SCL_Last)
            {
                if((k == 0) && (SCL_Now == 1)) SCK_Status = 1;

                if(SCL_Now == 1)                           // SCL为高
                {
                    k++;
                    if(k < 9)
                    {
                        AnalyzeBuf[j * 3 + 0] |= (SDA_Now << (8 - k));
                    }
                    else if(k == 9)
                    {
                        if(SDA_Now)  Ack = 0;
                        else         Ack = 1;
                    }
                }
            }
            if(k <= 9)
            {
                if(SCK_Status) gSamplBuf[4 * i] |= 0x40;   // 0x40为数据解析第一通道
                if(k == 9)
                {
                    if(StartFlag)
                    {
                        StartFlag = 0;
                        AnalyzeBuf[j * 3 + 1] |= 0x01;     // start
                        AnalyzeBuf[j * 3 + 1] |= (AnalyzeBuf[j * 3 + 0] & 0x01) << 1; // 最低位置为读写 0:W,1:R
                        AnalyzeBuf[j * 3 + 1] |= (Ack & 0x01) << 2;
                    }
                    else
                    {
                        AnalyzeBuf[j * 3 + 1] |= 0x00;     // no start
                        AnalyzeBuf[j * 3 + 1] |= (Ack & 0x01) << 2;
                    }
                    k = 0;
                    j++;
                    SCK_Status = 0;
                }
            }
        }
        SDA_Last = SDA_Now;
        SCL_Last = SCL_Now;
    }
}

/*******************************************************************************
 * FunctionName : Show_I2C_AnalyzeData
 * Description  : 
*******************************************************************************/
void Show_I2C_AnalyzeData(void)
{
    u8  Str[10];
//  u8  Length = 0;
    u8  StopFlag = 0;
    u8  Data_Format = 0;
    u16 StartCnt = 0;
    u16 StopCnt = 0;
    u16 DateCnt = 0;
    u16 DecodeWidth = 0;
    u16 LCD_Point = 0;
    u16 FrameWidth = 0;
    u16 RW_Posi = 0;
    u16 StartPosi = 0;

    Data_Format = gInputSubParam[IN_I2C][I2C_DATA_FORMAT];
    DateCnt = I2C_AnalyzeStartCnt(gLastX_Time);

//  解析显示的字符类型宽度
    switch(Data_Format)
    {
    case 0:
        DecodeWidth = ASCII_WIDTH;
        break;
    case 1:
        DecodeWidth = DEX_WIDTH;
        break;
    case 2:
        DecodeWidth = HEX_WIDTH;
        break;
    default:
        break;
    }
//  根据当前显示的图形解析数据
    while(LCD_Point < (SHOW_WIDTH - 1))
    {
//      一个数据传输完成
        if((StopFlag == 0) && ((gLCD_Backup[LCD_Point] & 0x10) == 0) && ((gLCD_Backup[LCD_Point + 1] & 0x10) == 0x10))      // 由低变高
        {
            StartCnt = LCD_Point + 3;
        }
        else if((StopFlag == 0) && ((gLCD_Backup[LCD_Point] & 0x10) == 0x10) && ((gLCD_Backup[LCD_Point + 1] & 0x10) == 0)) // 由高变低
        {
            StopCnt = LCD_Point;
            FrameWidth = StopCnt - StartCnt;
            StopFlag = 1;
        }
        if(StopFlag == 1)
        {
            if(AnalyzeBuf[DateCnt * 3 + 1] & 0x01)                                 // 开始位
            {
                if(gInputSubParam[IN_I2C][0]) AnalyzeBuf[DateCnt * 3 + 0] &= 0xFE; // R/W 置0
            }
            switch(Data_Format)                                                    // 解析显示类型
            {
            case ASCII:
                Char2Str(Str, AnalyzeBuf[DateCnt * 3 + 0]);
                break;
            case DEX:
                u8ToDec3Str(Str, AnalyzeBuf[DateCnt * 3 + 0]);
                break;
            case HEX:
                Char2HexFullStr(Str, AnalyzeBuf[DateCnt * 3 + 0]);
                break;
            default:
                break;
            }
            if(FrameWidth > (DecodeWidth / 2))
            {
                if(AnalyzeBuf[DateCnt * 3 + 1] & 0x01)                             // 开始位
                {
                    RW_Posi = 7 * 2;
                    Disp_Str7x9(40 + StartCnt + StartPosi, 102, BLK, WHT, PRN, THIN, (u8*)((AnalyzeBuf[DateCnt * 3 + 1] & 0x02) ? "r:" : "w:"));
                }
                else
                {
                    RW_Posi = 0;
                }
                Disp_Str7x9(40 + StartCnt + RW_Posi + StartPosi, 102, BLK, WHT, PRN, THIN, Str);
                Disp_Str7x9(40 + StartCnt + DecodeWidth + RW_Posi + StartPosi, 102, BLK, WHT, PRN, THIN, (u8*)((AnalyzeBuf[DateCnt * 3 + 1] & 0x04) ? " ACK" : " NAK"));
            }
            StopFlag = 0;
            DateCnt++;
        }
        LCD_Point++;
    }
}

/*******************************************************************************
 * FunctionName : I2C_AnalyzeStartCnt
 * Description  : 
 * Param        : u64 StartTime 
 * Return       : u16   
*******************************************************************************/
u16 I2C_AnalyzeStartCnt(u64 StartTime)
{
    u8  Status = 0;
    u8  StartFlag = 0;
//  u8  StopFlag = 0;
    u8  SCK_Cnt = 0;
    u8  ALL_Start = 0;
    u8  SDA_Now = 1, SDA_Last = 1;
    u8  SCL_Now = 1, SCL_Last = 1;
    u16 i = 0;
    u16 DataCnt = 0;
    u32 TransTime = 0;
    u64 TempTime = 0;

    memset(AnalyzeTime, 0, sizeof(AnalyzeTime));
    for(i = TRI_START_NUM; i < RECORD_DEPTH; i++)
    {
        Status = TransStatusData(i);                        // 读取状态
        SDA_Now = Status & 0x01;                            // sda状态
        SCL_Now = (Status >> 1) & 0x01;                     // sck状态
        TransTime = TransformTime(i + 1);
        AnalyzeTime[DataCnt] += TransTime;
        if((SCL_Now == 1) && (SCL_Last == 1) && (SDA_Last == 1) && (SDA_Now == 0)) // SCL为高时，SDA由高变低为start标识
        {
            ALL_Start = 1;
        }
        if((SCL_Now == 1) && (SCL_Last == 1) && (SDA_Last == 0) && (SDA_Now == 1)) // SCL为高时，SDA由低变高为stop标识
        {
            ALL_Start = 0;
        }
        if(ALL_Start == 1)
        {
            if((SCL_Last == 0) && (SCL_Now == 1) && (StartFlag == 0))
            {
                StartFlag = 1;
            }
        }
        else
        {
            StartFlag = 0;
            SCK_Cnt = 0;
        }
        if((StartFlag == 1) && (SCL_Now != SCL_Last)) SCK_Cnt++;

        if(StartFlag && (SCK_Cnt == 17))                   // 大于一个字节跳变结束
        {
            StartFlag = 0;
            SCK_Cnt = 0;
            DataCnt++;
        }
        SDA_Last = SDA_Now;
        SCL_Last = SCL_Now;
    }
    for(i = 0; i < (RECORD_DEPTH / 2); i++)
    {
        TempTime += AnalyzeTime[i];

        if(TempTime >= StartTime) return i;
    }
    return 0;
}

/*******************************************************************************
 * FunctionName : UART_AnalyzeFrame
 * Description  : UART协议分析，确定协议框
*******************************************************************************/
void UART_AnalyzeFrame(void)
{
#define  NONE  0
#define  ODD   1                     // 奇数验证
#define  EVEN  2                     // 偶数验证

    u8  NowStatus = 1;               // 当前状态
    u8  LastStatus = 1;
    u8  StartFlag = 0;
    u8  BIT_Cnt = 0;
    u8  BIT_Sum = 0;
    u8  DataBits = 0;
//  u8  StopBits = 0;
    u8  ParityTpye = 0;
//  u8  InvertSignal = 0;
    u16 i = 0;
    u16 Baud = 0;
    u32 BIT_UnitTime = 0;
    u32 TransTime = 0;               // Transform Time

//  读取设置选项中的参数
    Baud = BaudRate[gInputSubParam[IN_UART][UART_BAUD_RATE]];
    DataBits = gInputSubParam[IN_UART][UART_DATA_BITS];
//  StopBits = gInputSubParam[IN_UART][UART_STOP_BITS];
    ParityTpye = gInputSubParam[IN_UART][UART_PARITY_TYPE];
//  InvertSignal = gInputSubParam[IN_UART][UART_INVERT_SIGN];

//  BIT_UnitTime = (100000000 / (Baud*100));                     // 单位是10ns
    BIT_UnitTime = (1000000 / Baud) - (1000000 / Baud / 20);     // 减少1/20

    memset(AnalyzeBuf, 0, RECORD_DEPTH * 2);

    for(i = TRI_START_NUM; i < RECORD_DEPTH; i++)
    {
        NowStatus = TransStatusData(i) & 0x01;                   // 通道1为UART
        TransTime = TransformTime(i + 1);
        if(LastStatus != NowStatus)
        {
//          如果余数大于单位时间的1/2，则bit加1
            if((TransTime % BIT_UnitTime) > (BIT_UnitTime / 2))
            {
                BIT_Cnt = (TransTime / BIT_UnitTime) + 1;
            }
            else
            {
                BIT_Cnt = TransTime / BIT_UnitTime;
            }
            if((StartFlag == 0) && (LastStatus == 1) && (NowStatus == 0))   // 由高变低为起始位
            {
                StartFlag = 1;                                              // 传输开始位
                gSamplBuf[4 * i] |= 0x40;                                   // 协议框状态
                if(BIT_Cnt > 0) BIT_Cnt--;                                  // 减去开始位
                if(BIT_Cnt > 0)
                {
                    BIT_Sum += BIT_Cnt;
                    if(ParityTpye == NONE)                                  // 无校验
                    {
                        if(BIT_Sum >= DataBits)
                        {
                            StartFlag = 0;                                  // 数据接收完成
                            BIT_Sum = 0;
                        }
                    }
                    else                                                    // 其它校验
                    {
                        if(BIT_Sum >= (DataBits + 1))
                        {
                            StartFlag = 0;
                            BIT_Sum = 0;
                        }
                    }
                }
            }
            else
            {
                if(StartFlag == 1)                                          // 找到开始位，读取后面的DataBits位数据
                {
                    gSamplBuf[4 * i] |= 0x40;

                    BIT_Sum += BIT_Cnt;
                    if(ParityTpye == NONE)
                    {
                        if(BIT_Sum >= DataBits)
                        {
                            StartFlag = 0;
                            BIT_Sum = 0;
                        }
                    }
                    else
                    {
                        if(BIT_Sum >= (DataBits + 1))
                        {
                            StartFlag = 0;
                            BIT_Sum = 0;
                        }
                    }
                }
            }
        }
        LastStatus = NowStatus;
    }
}

/*******************************************************************************
 * FunctionName : Show_UART_AnalyzeData
 * Description  : 显示uart协议解析的数据
*******************************************************************************/
void Show_UART_AnalyzeData(void)
{
    u8  i = 0;
    u8  Str[10];
    u8  DataBits = 0;
    u8  AnalyzeData = 0;
    u8  BIT_Order = 0;
    u8  Data_Format = 0;
    u16 Baud = 0;
    u16 DecodeWidth = 0;
    u16 StartPosi = 0;
    u16 LCD_Point = 0;
    u32 FrameWidth = 0;
    u32 BIT_UnitTime = 0;
    u32 BIT_UnitWidth = 0;

    Data_Format = gInputSubParam[IN_UART][UART_DATA_FORMAT];
    BIT_Order = gInputSubParam[IN_UART][UART_BIT_ORDER];
    DataBits = gInputSubParam[IN_UART][UART_DATA_BITS];
    Baud = BaudRate[gInputSubParam[IN_UART][UART_BAUD_RATE]];
//  BIT_UnitTime = (100000000 / (Baud*100));                                         // 单位是10ns
    BIT_UnitTime = (1000000 / Baud);                                                 // 单位是10ns
    BIT_UnitWidth = BIT_UnitTime * TIME_TO_POINT / gTB_Scale[gItemParam[TIMEBASE]];  // 传输一个bit的时间转换为LCD点数
    FrameWidth = BIT_UnitTime * 8 * TIME_TO_POINT / gTB_Scale[gItemParam[TIMEBASE]]; // 数据协议框宽度

//  解析显示的字符类型宽度
    switch(Data_Format)
    {
    case 0:
        DecodeWidth = ASCII_WIDTH;
        break;
    case 1:
        DecodeWidth = DEX_WIDTH;
        break;
    case 2:
        DecodeWidth = HEX_WIDTH;
        break;
    default:
        break;
    }
//  字符显示的开始位置
    StartPosi = (FrameWidth - DecodeWidth) / 2;
//  根据当前显示的图形解析数据
    while(LCD_Point < (SHOW_WIDTH - 1))
    {
//      一个数据传输完成
        if((gLCD_Backup[LCD_Point] & 0x10) && ((gLCD_Backup[LCD_Point + 1] & 0x10) == 0)) // 由高变低
        {
            if(LCD_Point > BIT_UnitWidth * DataBits)
            {
                AnalyzeData = 0;                                                          // 解析前数据清零

                if(BIT_Order == LSB)
                {
                    for(i = 0; i < DataBits; i++)
                    {
                        AnalyzeData |= ((gLCD_Backup[(LCD_Point - BIT_UnitWidth / 2) - (BIT_UnitWidth * i)] & 0x01) << (7 - i));
                    }
                }
                else                                                                      // MSB模式
                {
                    for(i = DataBits; i > 0; i--)
                    {
                        AnalyzeData |= ((gLCD_Backup[(LCD_Point - BIT_UnitWidth / 2) - (BIT_UnitWidth * i)] & 0x01) << i);
                    }
                }
                switch(Data_Format)                                                       // 解析显示类型
                {
                case ASCII:
                    Char2Str(Str, AnalyzeData);
                    break;
                case DEX:
                    u8ToDec3Str(Str, AnalyzeData);
                    break;
                case HEX:
                    Char2HexFullStr(Str, AnalyzeData);
                    break;
                default:
                    break;
                }
                if(LCD_Point > (StartPosi + DecodeWidth))
                {
                    Disp_Str7x9(40 + (LCD_Point - StartPosi - DecodeWidth), 102, BLK, WHT, PRN, THIN, Str);
                }
            }
        }
        LCD_Point++;
    }
}

/*******************************************************************************
 * FunctionName : Show_SPI_AnalyzeData
 * Description  : 
*******************************************************************************/
void Show_SPI_AnalyzeData(void)
{
    u8  Str[10];
    u8  Str1[10];
    u8  StopFlag = 0;
//  u8  CLK_Phase = 0;
//  u8  DataBits = 0;
//  u8  BIT_Order = 0;
//  u8  CS_Polarity = 0;
    u8  Data_Format = 0;
    u16 StartCnt = 0;
    u16 StopCnt = 0;
    u16 DateCnt = 0;
    u16 DecodeWidth = 0;
    u16 LCD_Point = 0;
    u16 FrameWidth = 0;
//  u8  StartFlag = 0;
//  u8  AnalyzeData = 0;
//  u8  BIT_Cnt = 0;
//  u16 i = 0;
//  u16 StartPosi = 0; 
//  u32 BIT_UnitTime = 0;
//  u32 BIT_UnitWidth = 0;

//  CS_Polarity = gInputSubParam[IN_SPI][SPI_CS_POLAR];
//  CLK_Phase = gInputSubParam[IN_SPI][SPI_CLK_PHASE];
//  DataBits = gInputSubParam[IN_SPI][SPI_WORD_SIZE];
//  BIT_Order = gInputSubParam[IN_SPI][SPI_BIT_ORDER];
    Data_Format = gInputSubParam[IN_SPI][SPI_DATA_FORMAT];
    DateCnt = SPI_AnalyzeDataStartCnt(gLastX_Time);

//  解析显示的字符类型宽度
    switch(Data_Format)
    {
    case 0:
        DecodeWidth = ASCII_WIDTH;
        break;
    case 1:
        DecodeWidth = DEX_WIDTH;
        break;
    case 2:
        DecodeWidth = HEX_WIDTH;
        break;
    default:
        break;
    }
//  根据当前显示的图形解析数据
    while(LCD_Point < (SHOW_WIDTH - 1))
    {
//      一个数据传输完成
        if((StopFlag == 0) && ((gLCD_Backup[LCD_Point] & 0x10) == 0) && ((gLCD_Backup[LCD_Point + 1] & 0x10) == 0x10))     // 由低变高
        {
            StartCnt = LCD_Point + 3;
        }
        else if((StopFlag == 0) && ((gLCD_Backup[LCD_Point] & 0x10) == 0x10) && ((gLCD_Backup[LCD_Point + 1] & 0x10) == 0)) // 由高变低
        {
            StopCnt = LCD_Point;
            FrameWidth = StopCnt - StartCnt;
            StopFlag = 1;
        }
        if(StopFlag == 1)
        {
            switch(Data_Format)    
            {
            case ASCII:
                Char2Str(Str, AnalyzeBuf[DateCnt * 3 + 0]);
                Char2Str(Str1, AnalyzeBuf[DateCnt * 3 + 1]);
                break;
            case DEX:
                u8ToDec3Str(Str, AnalyzeBuf[DateCnt * 3 + 0]);
                u8ToDec3Str(Str1, AnalyzeBuf[DateCnt * 3 + 1]);
                break;
            case HEX:
                Char2HexFullStr(Str, AnalyzeBuf[DateCnt * 3 + 0]);
                Char2HexFullStr(Str1, AnalyzeBuf[DateCnt * 3 + 1]);
                break;
            default:
                break;
            }
            if(FrameWidth > (DecodeWidth / 2))
            {
                Disp_Str7x9(40 + StartCnt, 102, BLK, WHT, PRN, THIN, Str);
                Disp_Str7x9(40 + StartCnt,  77, BLK, WHT, PRN, THIN, Str1);
            }
            StopFlag = 0;
            DateCnt++;
        }
        LCD_Point++;
    }
}

/*******************************************************************************
 * FunctionName : SPI_AnalyzeDataStartCnt
 * Description  : 
 * Param        : u64 StartTime 
 * Return       : u16   
*******************************************************************************/
u16 SPI_AnalyzeDataStartCnt(u64 StartTime)
{
    u8  Status = 0;
    u8  CS_Status = 0;
    u8  StartFlag = 0;
    u8  StopFlag = 0;
    u8  CS_Polarity = 0;
    u8  SCK_Now = 0;
    u8  SCK_Last = 0;
    u8  SCK_Cnt = 0;
    u16 i = 0;
    u16 DataCnt = 0;
    u32 TransTime = 0;
    u64 TempTime = 0;

    CS_Polarity = gInputSubParam[IN_SPI][SPI_CS_POLAR];
    SCK_Last = CS_Polarity;
    memset(AnalyzeTime, 0, sizeof(AnalyzeTime));
    for(i = TRI_START_NUM; i < RECORD_DEPTH; i++)
    {
        Status = TransStatusData(i);             // 读取状态
        CS_Status = (Status >> 3) & 0x01;        // cs状态
        SCK_Now = (Status >> 2) & 0x01;          // sck状态

        TransTime = TransformTime(i + 1);
        AnalyzeTime[DataCnt] += TransTime;

        if(CS_Status == CS_Polarity)
        {
            StartFlag = 1;
        }

        if((StartFlag) && (SCK_Now != SCK_Last)) SCK_Cnt++;

        if((StopFlag == 0) && (CS_Status != CS_Polarity))  // cs跳变时一个数据结束
        {
            StartFlag = 0;
            StopFlag = 1;
            SCK_Cnt = 0;
            DataCnt++;
        }
        else if(StartFlag && (SCK_Cnt >= 16))              // 大于一个字节跳变结束
        {
            StartFlag = 0;
            SCK_Cnt = 0;
            DataCnt++;
            StopFlag = 1;
        }
        SCK_Last = SCK_Now;
    }

    for(i = 0; i < (RECORD_DEPTH / 2); i++)
    {
        TempTime += AnalyzeTime[i];

        if(TempTime >= StartTime) return i;
    }
    return 0;
}

/*******************************************************************************
 * FunctionName : AnalyzeFrame
 * Description  : 协议分析数据框架
 * Param        : u8 Type  协议类型
*******************************************************************************/
void AnalyzeFrame(u8 Type)
{
    ClearFrameMarks();
    switch(Type)
    {
    case IN_SPI:
        SPI_AnalyzeFrame();
        break;
    case IN_I2C:
        IIC_AnalyzeFrame();
        break;
    case IN_UART:
        UART_AnalyzeFrame();
        break;
    case IN_USB:
        USB_AnalyzeFrame();
        break;
    case IN_CAN:
        CAN_AnalyzeFrame();
        break;
    case IN_DMX:
        DMX_AnalyzeFrame();
        break;
    case IN_SWD:
        SWD_AnalyzeFrame();
        break;
    default:
        break;
    }
}

/*******************************************************************************
 * FunctionName : Show_AnalyzeData
 * Description  : 显示协议分析数据
 * Param        : u8 Type 
*******************************************************************************/
void Show_AnalyzeData(u8 Type)
{
    switch(Type)
    {
    case IN_SPI:
        Show_SPI_AnalyzeData();
        break;
    case IN_I2C:
        Show_I2C_AnalyzeData();
        break;
    case IN_UART:
        Show_UART_AnalyzeData();
        break;
    case IN_USB:
        Show_USB_AnalyzeData();
        break;
    case IN_CAN:
        Show_CAN_AnalyzeData();
        break;
    case IN_DMX:
        Show_DMX_AnalyzeData();
        break;
    case IN_SWD:
        Show_SWD_AnalyzeData();
        break;
    default:
        break;
    }
}

/*******************************************************************************
 * Frame store shared by the USB, CAN and SWD decoders
 *
 * A frame is a record of FR_STRIDE bytes in AnalyzeBuf. The samples of a frame
 * are flagged with bit 6 of the sample info byte, which the waveform renderer
 * draws as the protocol box. AnalyzeTime holds the time spent up to the end of
 * each frame, used to find the first frame shown on screen.
*******************************************************************************/
#define FR_STRIDE  16
#define FR_MAX     (RECORD_DEPTH * 2 / FR_STRIDE)

static u16 gFrCnt = 0;
uc8 HexCh[] = "0123456789ABCDEF";

void ClearFrameMarks(void)
{
    u16 i;

    for(i = 0; i < RECORD_DEPTH; i++) gSamplBuf[4 * i] &= 0x3F;
}

static void FrBegin(void)
{
    memset(AnalyzeBuf, 0, RECORD_DEPTH * 2);
    memset(AnalyzeTime, 0, sizeof(AnalyzeTime));
    gFrCnt = 0;
}

// Flag samples s0..s1-1 and return the record, or 0 when full
static u8 *FrAdd(u16 s0, u16 s1)
{
    u16 s;

    if(gFrCnt >= FR_MAX) return 0;
    if(s1 > RECORD_DEPTH) s1 = RECORD_DEPTH;
    if(s1 <= s0) s1 = s0 + 1;
    for(s = s0; s < s1; s++) gSamplBuf[4 * s] |= 0x40;
    AnalyzeTime[gFrCnt] = s1;
    return &AnalyzeBuf[(u16)(gFrCnt++) * FR_STRIDE];
}

// Turn the stored end sample of each frame into the time since the previous end
static void FrEnd(void)
{
    u16 k, s, e, prev = TRI_START_NUM;
    u32 t;

    for(k = 0; k < gFrCnt; k++)
    {
        e = (u16)AnalyzeTime[k];
        t = 0;
        for(s = prev; s < e; s++) t += TransformTime(s + 1);
        AnalyzeTime[k] = t;
        if(e > prev) prev = e;
    }
}

static u16 FrStartCnt(u64 StartTime)
{
    u16 k;
    u64 sum = 0;

    for(k = 0; k < gFrCnt; k++)
    {
        sum += AnalyzeTime[k];
        if(sum > StartTime) return k;
    }
    return gFrCnt;
}

// Draw text only when all of it fits inside the box
static void FrText(u16 x, u16 y, u16 w, u8 *s)
{
    u16 n = 0;

    while(s[n]) n++;
    if((n == 0) || (n * 7 > w)) return;
    Disp_Str7x9(x, y, BLK, WHT, PRN, THIN, s);
}

static u8 FrByte(u8 *p, u8 v, u8 fmt)
{
    if(fmt == ASCII)
    {
        p[0] = (v >= 0x20 && v < 0x7F) ? v : '.';
        return 1;
    }
    if(fmt == DEX)
    {
        p[0] = '0' + v / 100;
        p[1] = '0' + (v / 10) % 10;
        p[2] = '0' + v % 10;
        return 3;
    }
    p[0] = HexCh[v >> 4];
    p[1] = HexCh[v & 15];
    return 2;
}

// Append up to n bytes, stop before max characters is exceeded
static u8 FrBytes(u8 *p, const u8 *src, u8 n, u8 fmt, u8 max)
{
    u8 i, len = 0, tmp[4], l;

    for(i = 0; i < n; i++)
    {
        l = FrByte(tmp, src[i], fmt);
        if(fmt != ASCII) l++;
        if(len + l > max) break;
        memcpy(&p[len], tmp, l);
        if(fmt != ASCII) p[len + l - 1] = ' ';
        len += l;
    }
    p[len] = 0;
    return len;
}

static u8 FrDec(u8 *p, u32 v)
{
    u8 t[10], n = 0, i;

    do
    {
        t[n++] = '0' + v % 10;
        v /= 10;
    } while(v);
    for(i = 0; i < n; i++) p[i] = t[n - 1 - i];
    p[n] = 0;
    return n;
}

static u8 FrHex(u8 *p, u32 v, u8 digits)
{
    u8 i;

    for(i = 0; i < digits; i++) p[i] = HexCh[(v >> (4 * (digits - 1 - i))) & 15];
    p[digits] = 0;
    return digits;
}

static void FrStr(u8 *p, const char *s)
{
    while(*s) *p++ = (u8)*s++;
    *p = 0;
}

// Walk the visible protocol boxes and call Draw for each one
static void FrShow(void (*Draw)(u8 *rec, u16 x, u16 w))
{
    u16 lp = 0, k, start = 0;

    k = FrStartCnt(gLastX_Time);
    while((lp < (SHOW_WIDTH - 1)) && (k < gFrCnt))
    {
        if(((gLCD_Backup[lp] & 0x10) == 0) && (gLCD_Backup[lp + 1] & 0x10))
        {
            start = lp + 1;
        }
        else if((gLCD_Backup[lp] & 0x10) && ((gLCD_Backup[lp + 1] & 0x10) == 0))
        {
            if(lp + 1 > start + 2) Draw(&AnalyzeBuf[k * FR_STRIDE], 40 + start + 2, lp - start - 1);
            k++;
        }
        lp++;
    }
    if((k < gFrCnt) && (gLCD_Backup[lp] & 0x10) && (lp > start + 2))
    {
        Draw(&AnalyzeBuf[k * FR_STRIDE], 40 + start + 2, lp - start - 1);
    }
}

/*******************************************************************************
 * DMX512: CH1, 250 kbaud, 8N2, LSB first. Break box, then slot boxes
 *   rec: [0] 0 break, 1 slot; [1] value; [2..3] slot index or break us; [4] bit0 stop error
*******************************************************************************/
#define DMX_BIT     400     // 250 kbaud in 10 ns units
#define DMX_BREAK   8800    // minimum break, 88 us
#define DMX_FERR    1       // flag: stop bit low

// Time of sample i relative to sample base, advanced by walking durations
static u16 DmxAt(u16 j, u32 *tj, u32 t)
{
    while((j + 1 < RECORD_DEPTH) && (*tj + TransformTime(j + 1) <= t))
    {
        *tj += TransformTime(j + 1);
        j++;
    }
    return j;
}

void DMX_AnalyzeFrame(void)
{
    u16 i, j, k, idx = 0;
    u32 d, tj, t;
    u8  v, ok, prev, st, *r;

    FrBegin();
    prev = TransStatusData(TRI_START_NUM) & 1;
    for(i = TRI_START_NUM + 1; i < RECORD_DEPTH - 1; i++)
    {
        st = TransStatusData(i) & 1;
        if(!(prev && !st)) { prev = st; continue; }
        prev = st;
        d = TransformTime(i + 1);                    // low time
        if(d >= DMX_BREAK)
        {
            r = FrAdd(i, i + 1);
            if(r)
            {
                r[0] = 0;
                d /= 100;
                r[2] = (u8)d;
                r[3] = (u8)(d >> 8);
            }
            idx = 0;
            continue;
        }
        // sample 8 data bits LSB first and the stop bit at bit centres
        j = i;
        tj = 0;
        v = 0;
        for(k = 0; k < 8; k++)
        {
            t = DMX_BIT * (k + 1) + DMX_BIT / 2;
            j = DmxAt(j, &tj, t);
            if(TransStatusData(j) & 1) v |= (u8)(1 << k);
        }
        j = DmxAt(j, &tj, DMX_BIT * 9 + DMX_BIT / 2);
        ok = TransStatusData(j) & 1;
        r = FrAdd(i, j);
        if(r)
        {
            r[0] = 1;
            r[1] = v;
            r[2] = (u8)idx;
            r[3] = (u8)(idx >> 8);
            r[4] = ok ? 0 : DMX_FERR;
        }
        idx++;
        i = j;
        prev = ok;
    }
    FrEnd();
}

static void DmxDraw(u8 *rec, u16 x, u16 w)
{
    u8 s[12], n;

    if(rec[0] == 0)
    {
        FrStr(s, "BREAK");
        FrText(x, 102, w, s);
        n = FrDec(s, ((u16)rec[2] | ((u16)rec[3] << 8)));
        s[n] = 'u';
        s[n + 1] = 0;
        FrText(x, 77, w, s);
        return;
    }
    n = FrByte(s, rec[1], gInputSubParam[IN_DMX][IN_DMX_FORMAT]);
    s[n] = (rec[4] & DMX_FERR) ? '!' : 0;
    s[n + 1] = 0;
    FrText(x, 102, w, s);
    if(rec[2] | rec[3])
    {
        n = FrDec(s, (u16)rec[2] | ((u16)rec[3] << 8));
        FrText(x, 77, w, s);
    }
    else
    {
        FrStr(s, "SC");
        FrText(x, 77, w, s);
    }
}

void Show_DMX_AnalyzeData(void)
{
    FrShow(DmxDraw);
}

/*******************************************************************************
 * SWD: CH1 = SWCLK, CH2 = SWDIO, SWDIO is sampled at each rising SWCLK edge
 *
 * Record: [0] 0 = packet, 1 = line reset
 *         [1] request: bit0 APnDP, bit1 RnW, bits3:2 A[3:2]
 *         [2] ACK (1 OK, 2 WAIT, 4 FAULT)
 *         [3] bit0 data valid, bit1 data parity ok, bit2 JTAG to SWD sequence
 *         [4..7] data word
*******************************************************************************/
#define SW_IDLE  0
#define SW_REQ   1
#define SW_TRN   2
#define SW_ACK   3
#define SW_RD    4
#define SW_WTRN  5
#define SW_WR    6
#define SW_END   7

typedef struct
{
    u8  mode, n, req, ack, par, ones, sel, fl;
    u16 s0, onesS, hist, histRun;
    u32 data;
} SwdCtx;

static SwdCtx sw;

static void SwdEmit(u8 type, u16 s0, u16 s1)
{
    u8 *r = FrAdd(s0, s1);

    if(r == 0) return;
    r[0] = type;
    r[1] = sw.req;
    r[2] = sw.ack;
    r[3] = sw.fl;
    r[4] = (u8)sw.data;
    r[5] = (u8)(sw.data >> 8);
    r[6] = (u8)(sw.data >> 16);
    r[7] = (u8)(sw.data >> 24);
}

static u8 SwdParity32(u32 v)
{
    v ^= v >> 16;
    v ^= v >> 8;
    v ^= v >> 4;
    v ^= v >> 2;
    v ^= v >> 1;
    return (u8)(v & 1);
}

static void SwdBit(u8 bit, u16 i)
{
    u8 prev = sw.ones;
    u8 bad = 0;

    if(bit)
    {
        if(sw.ones == 0)
        {
            sw.onesS = i;
            sw.histRun = sw.hist;
        }
        if(sw.ones < 255) sw.ones++;
    }
    else
    {
        sw.ones = 0;
        if(prev >= 50)                         // line reset ends with a zero
        {
            sw.req = 0; sw.ack = 0; sw.data = 0;
            sw.fl = ((sw.histRun >> 3) == 0x079E) ? 0x04 : 0;
            SwdEmit(1, sw.onesS, i);
            sw.mode = SW_IDLE;
        }
    }
    sw.hist = (sw.hist >> 1) | ((u16)bit << 15);

    switch(sw.mode)
    {
    case SW_IDLE:
        if(bit && (sw.ones == 1))
        {
            sw.mode = SW_REQ;
            sw.n = 1;
            sw.req = 0;
            sw.par = 0;
            sw.s0 = i;
        }
        break;
    case SW_REQ:
        switch(sw.n)
        {
        case 1: sw.req |= bit;       break;
        case 2: sw.req |= bit << 1;  break;
        case 3: sw.req |= bit << 2;  break;
        case 4: sw.req |= bit << 3;  break;
        case 5: sw.par = bit;        break;
        case 6: if(bit)  bad = 1;    break;     // stop bit is 0
        default:
            if(!bit) bad = 1;                   // park bit is 1
            else if((((sw.req) ^ (sw.req >> 1) ^ (sw.req >> 2) ^ (sw.req >> 3)) & 1) != sw.par) bad = 1;
            break;
        }
        if(bad) sw.mode = SW_IDLE;
        else if(sw.n == 7) sw.mode = SW_TRN;
        sw.n++;
        break;
    case SW_TRN:
        sw.mode = SW_ACK;
        sw.n = 0;
        sw.ack = 0;
        break;
    case SW_ACK:
        sw.ack |= bit << sw.n;
        if(++sw.n == 3)
        {
            sw.data = 0;
            sw.fl = 0;
            sw.n = 0;
            if(sw.ack == 1)
            {
                sw.mode = (sw.req & 2) ? SW_RD : SW_WTRN;
            }
            else
            {
                SwdEmit(0, sw.s0, i);
                sw.mode = SW_END;
                sw.ones = 0;
            }
        }
        break;
    case SW_WTRN:
        sw.mode = SW_WR;
        break;
    case SW_END:                                // turnaround after read or error
        sw.mode = SW_IDLE;
        sw.ones = 0;
        break;
    default:                                    // SW_RD, SW_WR
        if(sw.n < 32)
        {
            if(bit) sw.data |= (u32)1 << sw.n;
        }
        else
        {
            sw.fl = 0x01 | ((SwdParity32(sw.data) == bit) ? 0x02 : 0);
            SwdEmit(0, sw.s0, i);
            sw.mode = (sw.mode == SW_RD) ? SW_END : SW_IDLE;
            sw.ones = 0;
        }
        sw.n++;
        break;
    }
}

void SWD_AnalyzeFrame(void)
{
    u8  st, clk, clkL, dioL;
    u16 i;

    FrBegin();
    memset(&sw, 0, sizeof(sw));
    st = TransStatusData(TRI_START_NUM);
    clkL = st & 1;
    dioL = (st >> 1) & 1;
    for(i = TRI_START_NUM + 1; i < RECORD_DEPTH; i++)
    {
        st = TransStatusData(i);
        clk = st & 1;
        if(clk && !clkL) SwdBit(dioL, i);       // SWDIO just before the edge
        clkL = clk;
        dioL = (st >> 1) & 1;
    }
    FrEnd();
}

static void SwdDraw(u8 *rec, u16 x, u16 w)
{
    u8  s[24], ap = rec[1] & 1, rd = (rec[1] >> 1) & 1, a = (rec[1] >> 2) & 3;
    u8  fmt = gInputSubParam[IN_SWD][IN_SWD_FORMAT];
    u32 d;

    if(rec[0])
    {
        FrStr(s, (rec[3] & 4) ? "J>S RST" : "RESET");
        FrText(x, 102, w, s);
        return;
    }
    if(ap)
    {
        FrStr(s, rd ? "AP RD " : "AP WR ");
        s[6] = HexCh[a * 4];
        s[7] = 0;
    }
    else if(rd)
    {
        FrStr(s, (a == 0) ? "IDCODE" : (a == 1) ? "CTRL/STAT" : (a == 2) ? "RESEND" : "RDBUFF");
    }
    else
    {
        FrStr(s, (a == 0) ? "ABORT" : (a == 1) ? "CTRL/STAT" : (a == 2) ? "SELECT" : "WR 0xC");
    }
    FrText(x, 102, w, s);

    if(rec[2] == 1)
    {
        d = rec[4] | ((u32)rec[5] << 8) | ((u32)rec[6] << 16) | ((u32)rec[7] << 24);
        if(fmt == DEX) FrDec(s, d);
        else           FrHex(s, d, 8);
        if(!(rec[3] & 2)) strcat((char *)s, "!");
    }
    else
    {
        FrStr(s, (rec[2] == 2) ? "WAIT" : (rec[2] == 4) ? "FAULT" : "ACK?");
    }
    FrText(x, 77, w, s);
}

void Show_SWD_AnalyzeData(void)
{
    FrShow(SwdDraw);
}

/*******************************************************************************
 * CAN: CH1 = bus level, dominant = 0 (CH1 inverted when Invert Signal is on)
 *
 * Record: [0] bit0 extended, bit1 RTR, bit2 CRC ok, bit3 error, bit4 ACK seen
 *         [1] DLC, [2..5] identifier, [6..13] data bytes
*******************************************************************************/
#define CAN_EXT   0x01
#define CAN_RTR   0x02
#define CAN_CRCOK 0x04
#define CAN_ERR   0x08
#define CAN_ACK   0x10

uc32 CanBitTime[8] = { 100, 125, 200, 400, 800, 1000, 2000, 5000 };   // 10 ns units

typedef struct
{
    u8  st, last, same, tailChk, tailN, ext, rtr, dlc, fl;
    u16 cn, hdr, dEnd, cEnd, rec, crc, crcRx, s0, delimS;
    u32 id;
    u8  data[8];
} CanCtx;

static CanCtx cx;

static u16 CanCrc(u16 crc, u8 b)
{
    u8 n = ((crc >> 14) & 1) ^ b;

    crc = (crc << 1) & 0x7FFF;
    if(n) crc ^= 0x4599;
    return crc;
}

static void CanEmit(u16 s1)
{
    u8 *r;

    if((cx.s0 == TRI_START_NUM) && !(cx.fl & CAN_CRCOK))    // partial frame at capture start
    {
        cx.st = 0;
        return;
    }
    r = FrAdd(cx.s0, s1);
    if(r != 0)
    {
        r[0] = cx.fl | (cx.ext ? CAN_EXT : 0) | (cx.rtr ? CAN_RTR : 0);
        r[1] = cx.dlc;
        r[2] = (u8)cx.id;
        r[3] = (u8)(cx.id >> 8);
        r[4] = (u8)(cx.id >> 16);
        r[5] = (u8)(cx.id >> 24);
        memcpy(&r[6], cx.data, 8);
    }
    cx.st = 0;
}

static void CanFeed(u8 b, u16 rs)
{
    u16 p;
    u8  nb;

    if(cx.st == 0)
    {
        if(b == 0 && cx.rec >= 7)
        {
            u16 rec = cx.rec;

            memset(&cx, 0, sizeof(cx));
            cx.rec = rec;
            cx.st = 1;
            cx.s0 = rs;
            cx.last = 0;
            cx.same = 1;
            cx.cn = 1;
            cx.hdr = cx.dEnd = cx.cEnd = 0xFFFF;
            cx.crc = CanCrc(0, 0);
        }
        else if(b)
        {
            if(cx.rec < 0xFFFF) cx.rec++;
        }
        else
        {
            cx.rec = 0;
        }
        return;
    }

    if((cx.st == 1) || cx.tailChk)
    {
        if(cx.same == 5)                       // stuff bit
        {
            if(b == cx.last)
            {
                cx.fl |= CAN_ERR;
                CanEmit(rs);
                cx.rec = 0;
                return;
            }
            cx.last = b;
            cx.same = 1;
            if(cx.tailChk)
            {
                cx.tailChk = 0;
                cx.st = 2;
                cx.tailN = 0;
            }
            return;
        }
        if(b == cx.last) cx.same++;
        else { cx.last = b; cx.same = 1; }
        if(cx.tailChk)
        {
            cx.tailChk = 0;
            cx.st = 2;
            cx.tailN = 0;
        }
    }

    if(cx.st == 1)
    {
        p = cx.cn++;
        if(p < cx.dEnd) cx.crc = CanCrc(cx.crc, b);
        if(p <= 11)                 cx.id = (cx.id << 1) | b;
        else if(p == 12)            cx.rtr = b;
        else if(p == 13)            cx.ext = b;
        else if(!cx.ext)
        {
            if(p >= 15 && p <= 18)  cx.dlc = (cx.dlc << 1) | b;
        }
        else
        {
            if(p <= 31)             cx.id = (cx.id << 1) | b;
            else if(p == 32)        cx.rtr = b;
            else if(p >= 35 && p <= 38) cx.dlc = (cx.dlc << 1) | b;
        }
        nb = cx.ext ? 38 : 18;
        if(p == nb)                            // last DLC bit
        {
            cx.hdr = p + 1;
            nb = (cx.rtr || cx.dlc == 0) ? 0 : ((cx.dlc > 8) ? 8 : cx.dlc);
            cx.dEnd = cx.hdr + 8 * nb;
            cx.cEnd = cx.dEnd + 15;
        }
        else if((p >= cx.hdr) && (p < cx.dEnd))
        {
            nb = (p - cx.hdr) >> 3;
            cx.data[nb] = (cx.data[nb] << 1) | b;
        }
        else if((p >= cx.dEnd) && (p < cx.cEnd))
        {
            cx.crcRx = (cx.crcRx << 1) | b;
            if(p + 1 == cx.cEnd)
            {
                if(cx.crcRx == cx.crc) cx.fl |= CAN_CRCOK;
                cx.tailChk = 1;
            }
        }
        return;
    }

    if(cx.tailN == 0)                          // CRC delimiter
    {
        cx.delimS = rs;
        if(b == 0) cx.fl |= CAN_ERR;
        cx.tailN = 1;
    }
    else                                       // ACK slot
    {
        if(b == 0) cx.fl |= CAN_ACK;
        CanEmit(cx.delimS);
        cx.rec = b ? 1 : 0;
    }
}

static void CanRun(u8 lvl, u32 dur, u16 rs, u32 T)
{
    u32 nb = (dur + T / 2) / T, k;

    if(nb == 0) return;
    if((cx.st == 0) && lvl)
    {
        nb += cx.rec;
        cx.rec = (nb > 0xFFFF) ? 0xFFFF : (u16)nb;
        return;
    }
    if(nb > 40) nb = 40;
    for(k = 0; k < nb; k++) CanFeed(lvl, rs);
}

void CAN_AnalyzeFrame(void)
{
    u8  inv = gInputSubParam[IN_CAN][IN_CAN_INVERT];
    u8  lvl, runL;
    u16 i, runS;
    u32 T = CanBitTime[gInputSubParam[IN_CAN][IN_CAN_RATE]], runD;

    FrBegin();
    memset(&cx, 0, sizeof(cx));
    cx.rec = 7;                                // assume an idle bus before the capture
    runS = TRI_START_NUM;
    runL = (TransStatusData(TRI_START_NUM) & 1) ^ inv;
    runD = 0;
    for(i = TRI_START_NUM; i < RECORD_DEPTH; i++)
    {
        lvl = (TransStatusData(i) & 1) ^ inv;
        if(lvl != runL)
        {
            CanRun(runL, runD, runS, T);
            runL = lvl;
            runS = i;
            runD = 0;
        }
        runD += TransformTime(i + 1);
    }
    CanRun(runL, runD, runS, T);
    FrEnd();
}

static void CanDraw(u8 *rec, u16 x, u16 w)
{
    u8  s[28], n, fmt = gInputSubParam[IN_CAN][IN_CAN_FORMAT];
    u32 id = rec[2] | ((u32)rec[3] << 8) | ((u32)rec[4] << 16) | ((u32)rec[5] << 24);

    if(rec[0] & CAN_ERR)
    {
        FrStr(s, "ERR");
        FrText(x, 102, w, s);
        return;
    }
    n = (rec[0] & CAN_EXT) ? FrHex(s, id, 8) : FrHex(s, id, 3);
    if(rec[0] & CAN_RTR) FrStr(&s[n], " RTR");
    else
    {
        s[n++] = ' ';
        s[n++] = 'L';
        FrDec(&s[n], rec[1]);
    }
    if(!(rec[0] & CAN_CRCOK)) strcat((char *)s, "!");
    FrText(x, 102, w, s);
    if(!(rec[0] & CAN_RTR) && rec[1])
    {
        FrBytes(s, &rec[6], (rec[1] > 8) ? 8 : rec[1], fmt, w / 7);
        FrText(x, 77, w, s);
    }
}

void Show_CAN_AnalyzeData(void)
{
    FrShow(CanDraw);
}

/*******************************************************************************
 * USB: CH1 = D+, CH2 = D-, low speed (1.5 Mbit/s) or full speed (12 Mbit/s)
 *
 * Record: [0] PID byte
 *         [1] bit0 PID ok, bit1 CRC ok, bit2 stuffing error, bit3 length error
 *         [2] token: 1, data: 2, handshake: 3, special: 0
 *         [3..4] token: address, endpoint; SOF: frame number; data: length
 *         [6..13] first payload bytes
*******************************************************************************/
#define UF_PIDOK  0x01
#define UF_CRCOK  0x02
#define UF_STUFF  0x04
#define UF_LEN    0x08

#define U_J    0
#define U_K    1
#define U_SE0  2
#define U_SE1  3

#define UM_IDLE  0
#define UM_PKT   1

typedef struct
{
    u8  mode, idleJ, bitIdx, ones, k, cur, fl, pid, nb;
    u8  head[10];
    u16 s0, crc16;
    u32 nbytes;
    u8  tok[2];
    u8  ls;
    u32 num;
} UsbCtx;

static UsbCtx us;

static void UsbAbort(void)
{
    us.mode = UM_IDLE;
    us.idleJ = 0;
}

static u8 UsbCrc5(u16 v11)
{
    u8 crc = 0x1F, i, b;

    for(i = 0; i < 11; i++)
    {
        b = (v11 >> i) & 1;
        if(((crc >> 4) ^ b) & 1) crc = ((crc << 1) ^ 0x05) & 0x1F;
        else                     crc = (crc << 1) & 0x1F;
    }
    return crc ^ 0x1F;
}

static u8 Rev5(u8 v)
{
    return ((v & 1) << 4) | ((v & 2) << 2) | (v & 4) | ((v & 8) >> 2) | ((v & 16) >> 4);
}

static void UsbFeed(u8 bit)
{
    u8 j;

    if(us.bitIdx < 7)
    {
        if(bit) { UsbAbort(); return; }
        us.bitIdx++;
        return;
    }
    if(us.bitIdx == 7)
    {
        if(!bit) { UsbAbort(); return; }
        us.bitIdx = 8;
        us.ones = 1;
        return;
    }
    if(us.ones == 6)                            // stuffed zero
    {
        if(bit) us.fl |= UF_STUFF;
        us.ones = 0;
        return;
    }
    if(bit) us.ones++;
    else    us.ones = 0;
    us.cur |= bit << us.k;
    if(++us.k == 8)
    {
        if(us.nbytes == 0)
        {
            us.pid = us.cur;
            us.crc16 = 0xFFFF;
        }
        else
        {
            if(us.nbytes <= 10) us.head[us.nbytes - 1] = us.cur;
            us.crc16 ^= us.cur;
            for(j = 0; j < 8; j++) us.crc16 = (us.crc16 & 1) ? ((us.crc16 >> 1) ^ 0xA001) : (us.crc16 >> 1);
        }
        us.nbytes++;
        us.k = 0;
        us.cur = 0;
    }
}

static void UsbFinish(u16 s1)
{
    u8  *r;
    u8  grp, fl = us.fl;
    u32 pay;
    u16 v;

    if(us.nbytes == 0)
    {
        UsbAbort();
        return;
    }
    if((us.pid & 0x0F) == ((~us.pid >> 4) & 0x0F)) fl |= UF_PIDOK;
    if(us.k != 0) fl |= UF_LEN;
    grp = us.pid & 3;
    r = FrAdd(us.s0, s1);
    if(r != 0)
    {
        r[0] = us.pid;
        r[2] = (grp == 1) ? 1 : (grp == 3) ? 2 : (grp == 2) ? 3 : 0;
        if(grp == 1)                            // token or SOF
        {
            if(us.nbytes == 3)
            {
                v = us.head[0] | ((u16)us.head[1] << 8);
                if(UsbCrc5(v & 0x7FF) == Rev5((us.head[1] >> 3) & 0x1F)) fl |= UF_CRCOK;
                if((us.pid & 0x0F) == 0x05)         // SOF
                {
                    r[3] = us.head[0];
                    r[4] = us.head[1] & 7;
                }
                else
                {
                    r[3] = us.head[0] & 0x7F;
                    r[4] = (us.head[0] >> 7) | ((us.head[1] & 7) << 1);
                }
            }
        }
        else if(grp == 3)                       // data
        {
            if(us.nbytes >= 3)
            {
                pay = us.nbytes - 3;
                if(us.crc16 == 0xB001) fl |= UF_CRCOK;
                r[3] = (u8)pay;
                r[4] = (u8)(pay >> 8);
                memcpy(&r[6], us.head, (pay > 8) ? 8 : pay);
            }
        }
        else
        {
            fl |= UF_CRCOK;
        }
        r[1] = fl;
    }
    UsbAbort();
}

// One line state run: class, length in 10 ns units, first sample
static void UsbConsume(u8 c, u32 d, u16 s)
{
    u32 nb = (d * 3 + us.num / 2) / us.num, k;

    if(us.mode == UM_IDLE)
    {
        if(c == U_J) us.idleJ = 1;
        else if((c == U_K) && us.idleJ)
        {
            us.mode = UM_PKT;
            us.s0 = s;
            us.bitIdx = 0;
            us.k = 0;
            us.cur = 0;
            us.ones = 0;
            us.fl = 0;
            us.nbytes = 0;
            if(nb == 0) nb = 1;
        }
        else return;
    }
    if(us.mode != UM_PKT) return;

    if(c == U_SE0)
    {
        if(nb >= 1) UsbFinish(s);
        return;
    }
    if(c == U_SE1)
    {
        UsbAbort();
        return;
    }
    if(nb == 0) nb = 1;
    if(nb > 8) nb = 8;
    UsbFeed(0);
    if(us.mode != UM_PKT) return;
    for(k = 1; k < nb; k++)
    {
        UsbFeed(1);
        if(us.mode != UM_PKT) return;
    }
}

void USB_AnalyzeFrame(void)
{
    u8  c, st, dp, dm, cc = 0, have = 0, pv = 0, pc = 0;
    u16 i, cs = 0, ps = 0;
    u32 cd = 0, pd = 0, carry = 0, glitch, d;

    FrBegin();
    memset(&us, 0, sizeof(us));
    us.ls = (gInputSubParam[IN_USB][IN_USB_SPEED] == 0);
    us.num = us.ls ? 200 : 25;                  // bit time = num / 3 units
    glitch = us.ls ? 22 : 3;
    us.idleJ = 1;

    for(i = TRI_START_NUM; i <= RECORD_DEPTH; i++)
    {
        if(i < RECORD_DEPTH)
        {
            st = TransStatusData(i);
            dp = st & 1;
            dm = (st >> 1) & 1;
            if(us.ls) { u8 t = dp; dp = dm; dm = t; }    // J is D+ high at full speed
            c = (dp && !dm) ? U_J : (!dp && dm) ? U_K : (!dp && !dm) ? U_SE0 : U_SE1;
            d = TransformTime(i + 1);
        }
        else
        {
            c = 0xFF;
            d = 0;
        }
        if(have && (c == cc)) { cd += d; continue; }
        if(have)                                 // run cc is complete
        {
            if(cd < glitch) carry += cd;
            else
            {
                cd += carry;
                carry = 0;
                if(pv && (pc == cc)) pd += cd;
                else
                {
                    if(pv) UsbConsume(pc, pd, ps);
                    pc = cc; pd = cd; ps = cs; pv = 1;
                }
            }
        }
        cc = c; cd = d; cs = i; have = 1;
    }
    if(pv) UsbConsume(pc, pd, ps);
    FrEnd();
}

static void UsbDraw(u8 *rec, u16 x, u16 w)
{
    u8  s[28], n, pid = rec[0] & 0x0F, fmt = gInputSubParam[IN_USB][IN_USB_FORMAT];
    u8  grp = rec[0] & 3;
    u32 len;
    const char *name = "?";

    switch(pid)
    {
    case 0x1: name = "OUT";    break;
    case 0x9: name = "IN";     break;
    case 0x5: name = "SOF";    break;
    case 0xD: name = "SETUP";  break;
    case 0x3: name = "DATA0";  break;
    case 0xB: name = "DATA1";  break;
    case 0x7: name = "DATA2";  break;
    case 0xF: name = "MDATA";  break;
    case 0x2: name = "ACK";    break;
    case 0xA: name = "NAK";    break;
    case 0xE: name = "STALL";  break;
    case 0x6: name = "NYET";   break;
    case 0xC: name = "PRE";    break;
    case 0x8: name = "SPLIT";  break;
    case 0x4: name = "PING";   break;
    default: break;
    }
    FrStr(s, name);
    n = strlen((char *)s);
    if(grp == 1)
    {
        s[n++] = ' ';
        if(pid == 0x5) FrDec(&s[n], rec[3] | ((u16)rec[4] << 8));
        else
        {
            n += FrDec(&s[n], rec[3]);
            s[n++] = '.';
            FrDec(&s[n], rec[4]);
        }
    }
    else if(grp == 3)
    {
        len = rec[3] | ((u16)rec[4] << 8);
        s[n++] = ' ';
        n += FrDec(&s[n], len);
        s[n++] = 'B';
        s[n] = 0;
    }
    if(!(rec[1] & UF_PIDOK)) strcat((char *)s, "?");
    else if(!(rec[1] & UF_CRCOK)) strcat((char *)s, "!");
    FrText(x, 102, w, s);
    if((grp == 3) && (rec[3] | rec[4]))
    {
        len = rec[3] | ((u16)rec[4] << 8);
        FrBytes(s, &rec[6], (len > 8) ? 8 : (u8)len, fmt, w / 7);
        FrText(x, 77, w, s);
    }
}

void Show_USB_AnalyzeData(void)
{
    FrShow(UsbDraw);
}
