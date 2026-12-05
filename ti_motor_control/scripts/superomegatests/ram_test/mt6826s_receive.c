/* Appended to the archived MT6826S.c by the RAM builder. */

MT6826S_Frame MT6826S_run(MT6826S_Handle obj)
{
    const uint32_t base = obj->spiBase;
    const uint32_t timer = CPUTIMER0_BASE;
    const uint32_t timeoutTicks = DEVICE_SYSCLK_FREQ / 125000UL; // 8 us
    uint32_t start = CPUTimer_getTimerCount(timer);
    uint16_t rx;
    uint16_t polls = 512U;

    // Three 16-bit words at 12.5 MHz take 3.84 us on the wire.
    // Also cap polls so a stopped timer cannot trap the ISR.
    for (;;)
    {
        rx = HWREGH(base + SPI_O_FFRX);
        if ((rx & (SPI_FFRX_RXFFST_M | SPI_FFRX_RXFFOVF)) >=
            (3U << SPI_FFRX_RXFFST_S))
        {
            break;
        }

        uint32_t now = CPUTimer_getTimerCount(timer);
        uint32_t elapsed = start - now;
        if (now > start)
        {
            elapsed += HWREG(timer + CPUTIMER_O_PRD) + 1U;
        }
        if (elapsed >= timeoutTicks || --polls == 0U)
        {
            break;
        }
    }

    if ((rx & (SPI_FFRX_RXFFST_M | SPI_FFRX_RXFFOVF)) !=
        (3U << SPI_FFRX_RXFFST_S))
    {
        SPI_resetRxFIFO(base);
        HWREGH(base + SPI_O_FFRX) |= SPI_FFRX_RXFFOVFCLR | SPI_FFRX_RXFFINTCLR;
        return MT6826S_FRAME_FIFO_ERROR;
    }

    uint16_t data[2];
    (void)SPI_readDataNonBlocking(base); // Command word
    data[0] = SPI_readDataNonBlocking(base);
    data[1] = SPI_readDataNonBlocking(base);
    HWREGH(base + SPI_O_FFRX) |= SPI_FFRX_RXFFINTCLR;

    uint32_t crc;
    calc_crc(data, &crc); // The assembly routine stores a full 32-bit register.
    if ((data[1] & 0xFFU) != crc)
    {
        obj->crcErrorCnt++;
        return MT6826S_FRAME_INVALID;
    }
    // MT6826S registers 0x004 and 0x005 contain reserved zeros and status bits.
    if ((data[0] & 1U) != 0U || (data[1] & 0xFF00U) != 0U)
    {
        return MT6826S_FRAME_INVALID;
    }

    obj->angleDataReg[0] = data[0] >> 1;
    obj->angleDataReg[1] = data[1];
    obj->crcCheck = (uint16_t)crc;

    obj->thetaMech_pu = (float32_t)obj->angleDataReg[0] * MT6826S_MECH_SCALAR;
    float32_t theta = obj->thetaMech_pu * obj->polePairs - obj->initThetaElec_PU;
    theta -= (float32_t)((int32_t)theta);
    if (theta < 0.0f)
    {
        theta += 1.0f;
    }
#if MT6826S_CAL_ENABLE
    if (obj->MT6826S_state == MT6826S_ALIGNMENT)
    {
        obj->initThetaElec_PU = obj->initThetaElec_PU * 0.90f + theta * 0.10f;
    }
#endif
    obj->thetaElec_pu = theta > 0.5f ? theta - 1.0f : theta;
    obj->thetaElec_rad = obj->thetaElec_pu * MATH_TWO_PI;
    return MT6826S_FRAME_READY;
}
