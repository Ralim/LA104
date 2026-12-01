#ifndef PIOGEN_H
#define PIOGEN_H

// Pin-level test pattern builders for the Out menu (CAN, DMX, USB, SWD).
// One byte per time slot: bit0 = P1 level, bit1 = P2 level.
// Pins: P1 = PB10, P2 = PB11. Slot lengths are in 72 MHz cycles.

#define PG_LEN      512
#define PG_CYC_CAN  144     // 500 kbit/s
#define PG_CYC_DMX  288     // 250 kbaud
#define PG_CYC_USB  48      // low speed, 1.5 Mbit/s
#define PG_CYC_SWD  36      // half bit, 1 MHz SWCLK

static u8  PgBuf[PG_LEN];
static u16 PgN;
static u8  PgUsbSt;         // 1 = J, 0 = K

static void PgAdd(u8 v, u16 n)
{
    while(n-- && (PgN < PG_LEN)) PgBuf[PgN++] = v;
}

/*********************************** CAN ************************************/

static u16 PgCrc15(const u8 *b, u16 n)
{
    u16 crc = 0, i;
    u8  nx;

    for(i = 0; i < n; i++)
    {
        nx = (u8)(((crc >> 14) & 1) ^ b[i]);
        crc = (u16)((crc << 1) & 0x7FFF);
        if(nx) crc ^= 0x4599;
    }
    return crc;
}

// Standard data frame, 11 bit ID, no ACK
static void PgCan(u16 id, const u8 *d, u8 len)
{
    u8  b[100], run = 0, last = 2;
    u16 n = 0, i, k, crc;

    b[n++] = 0;
    for(i = 0; i < 11; i++) b[n++] = (u8)((id >> (10 - i)) & 1);
    b[n++] = 0;                                    // RTR
    b[n++] = 0;                                    // IDE
    b[n++] = 0;                                    // r0
    for(i = 0; i < 4; i++) b[n++] = (u8)((len >> (3 - i)) & 1);
    for(k = 0; k < len; k++)
        for(i = 0; i < 8; i++) b[n++] = (u8)((d[k] >> (7 - i)) & 1);
    crc = PgCrc15(b, n);
    for(i = 0; i < 15; i++) b[n++] = (u8)((crc >> (14 - i)) & 1);

    PgN = 0;
    PgAdd(1, 4);
    for(i = 0; i < n; i++)
    {
        PgAdd(b[i], 1);
        if(b[i] == last) run++;
        else { last = b[i]; run = 1; }
        if(run == 5)                               // stuff bit
        {
            last = (u8)!b[i];
            PgAdd(last, 1);
            run = 1;
        }
    }
    PgAdd(1, 13);                                  // delimiters, ACK slot, EOF, IFS
    PgAdd(1, 4);
}

/*********************************** DMX ************************************/

static void PgDmx(const u8 *d, u8 n)
{
    u8 i, k;

    PgN = 0;
    PgAdd(1, 4);
    PgAdd(0, 24);                                  // break 96 us
    PgAdd(1, 3);                                   // MAB 12 us
    for(k = 0; k < n; k++)
    {
        PgAdd(0, 1);
        for(i = 0; i < 8; i++) PgAdd((u8)((d[k] >> i) & 1), 1);
        PgAdd(1, 2);
    }
    PgAdd(1, 6);
}

/*********************************** USB ************************************/

#define PG_J  2             // D+ low,  D- high
#define PG_K  1             // D+ high, D- low
#define PG_SE0 0

static u16 PgCrc16(const u8 *d, u8 n)
{
    u16 crc = 0xFFFF;
    u8  i, k;

    for(k = 0; k < n; k++)
    {
        crc ^= d[k];
        for(i = 0; i < 8; i++) crc = (crc & 1) ? (u16)((crc >> 1) ^ 0xA001) : (u16)(crc >> 1);
    }
    return (u16)~crc;
}

static u8 PgCrc5(u16 v)
{
    u8 crc = 0x1F, i;

    for(i = 0; i < 11; i++)
    {
        if(((crc >> 4) ^ (v >> i)) & 1) crc = (u8)(((crc << 1) ^ 0x05) & 0x1F);
        else crc = (u8)((crc << 1) & 0x1F);
    }
    return (u8)(crc ^ 0x1F);
}

static u8 PgRev5(u8 v)
{
    u8 r = 0, i;

    for(i = 0; i < 5; i++) if(v & (1 << i)) r |= (u8)(1 << (4 - i));
    return r;
}

static void PgUsbBit(u8 b, u8 *ones)
{
    if(!b) { PgUsbSt ^= 1; *ones = 0; }
    else (*ones)++;
    PgAdd(PgUsbSt ? PG_J : PG_K, 1);
    if(*ones == 6)                                 // bit stuffing
    {
        PgUsbSt ^= 1;
        PgAdd(PgUsbSt ? PG_J : PG_K, 1);
        *ones = 0;
    }
}

// Sync, bytes LSB first, EOP, idle
static void PgUsbPkt(const u8 *p, u8 n)
{
    u8 i, k, ones = 0;

    PgUsbSt = 1;
    for(i = 0; i < 7; i++) PgUsbBit(0, &ones);
    PgUsbBit(1, &ones);
    for(k = 0; k < n; k++)
        for(i = 0; i < 8; i++) PgUsbBit((u8)((p[k] >> i) & 1), &ones);
    PgAdd(PG_SE0, 2);
    PgAdd(PG_J, 10);
}

static void PgUsbTok(u8 pid, u16 v)
{
    u8 p[3];

    p[0] = (u8)((((~pid) & 0x0F) << 4) | pid);
    p[1] = (u8)v;
    p[2] = (u8)(((v >> 8) & 7) | (PgRev5(PgCrc5(v)) << 3));
    PgUsbPkt(p, 3);
}

static void PgUsbData(u8 pid, const u8 *d, u8 n)
{
    u8  p[12], k;
    u16 crc = PgCrc16(d, n);

    p[0] = (u8)((((~pid) & 0x0F) << 4) | pid);
    for(k = 0; k < n; k++) p[1 + k] = d[k];
    p[1 + n] = (u8)crc;
    p[2 + n] = (u8)(crc >> 8);
    PgUsbPkt(p, (u8)(n + 3));
}

// SOF, SETUP addr 3 ep 0, DATA0 GET_DESCRIPTOR(device), ACK
static void PgUsb(void)
{
    static const u8 req[8] = { 0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 0x40, 0x00 };
    u8 ack = 0xD2;

    PgN = 0;
    PgAdd(PG_J, 8);
    PgUsbTok(0x5, 5);
    PgUsbTok(0xD, 3);
    PgUsbData(0x3, req, 8);
    PgUsbPkt(&ack, 1);
}

/*********************************** SWD ************************************/

static u8 PgSwPar;

// Two slots per bit: SWCLK low then high with SWDIO held. P1 = SWCLK, P2 = SWDIO
static void PgSwBit(u8 b)
{
    PgAdd((u8)(b ? 2 : 0), 1);
    PgAdd((u8)(b ? 3 : 1), 1);
    PgSwPar ^= b;
}

static void PgSwBits(u32 v, u8 n)
{
    u8 i;

    for(i = 0; i < n; i++) PgSwBit((u8)((v >> i) & 1));
}

// Line reset, JTAG to SWD, line reset, IDCODE read answered with 0x1BA01477
static void PgSwd(void)
{
    u32 id = 0x1BA01477UL;
    u8  i;

    PgN = 0;
    PgAdd(0, 4);
    PgSwBits(0xFFFFFFFFUL, 32);
    PgSwBits(0xFFFFFFFFUL, 20);
    PgSwBits(0xE79E, 16);
    PgSwBits(0xFFFFFFFFUL, 32);
    PgSwBits(0xFFFFFFFFUL, 20);
    PgSwBits(0, 2);
    PgSwBits(0xA5, 8);                             // start, DP, read, A=0, parity, stop, park
    PgSwBit(1);                                    // turnaround
    PgSwBits(1, 3);                                // ACK OK
    PgSwPar = 0;
    PgSwBits(id, 32);
    PgSwBit(PgSwPar);                              // data parity
    PgSwBit(0);                                    // turnaround
    for(i = 0; i < 8; i++) PgSwBit(0);
    PgAdd(0, 4);
}

#endif
