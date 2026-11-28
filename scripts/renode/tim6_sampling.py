# -*- coding: utf-8 -*-
# Сценарий монитора Renode, загружается после dma_loss.py.
from Antmicro.Renode.Peripherals.Bus import Access, SysbusAccessWidth

TIM6_STEP = 0x400013fc
DAC_DHR1, DAC_DOR1 = 0x50000808, 0x5000082c
DMA1_CNDTR1 = 0x4002000c
ADC1_DR, ADC2_DR, ADC_CDR = 0x50000040, 0x50000140, 0x5000030c
ADC1_EVENT, ADC2_EVENT = 0x500003f4, 0x500003f8
ADC_FLAGS = 0xf0

WARMUP = 3
RING_WORDS = 2 * BLOCK_LEN
LUT = tuple(2048 + value for value in REFERENCE)


def run_tim6_sampling():
    machine = monitor.Machine
    bus = machine.SystemBus
    read = bus.ReadDoubleWord

    def check(address, expected, stage):
        actual = read(address)
        require(actual == expected, "{}: 0x{:08x} = 0x{:x}, ожидалось 0x{:x}".format(
            stage, address, actual, expected))

    def step(event, stage):
        bus.WriteDoubleWord(TIM6_STEP, 1)
        drive = LUT[(event - 2) % BLOCK_LEN] if event > 1 else 0
        check(TIM6_STEP, event, stage)
        check(DAC_DOR1, drive, stage)
        check(DAC_DHR1, LUT[(event - 1) % BLOCK_LEN], stage)
        check(DMA1_CNDTR1, BLOCK_LEN - event % BLOCK_LEN, stage)
        return drive

    expected = [0] * RING_WORDS

    def check_ring(ring, stage):
        data = bus.ReadBytes(ring, 4 * len(expected))
        for index, word in enumerate(expected):
            actual = BitConverter.ToUInt32(data, 4 * index)
            if actual != word:
                raise AssertionError("{}: кольцо[{}] = 0x{:08x}, ожидалось 0x{:08x}".format(
                    stage, index, actual, word))

    pre_start = []
    failures = []

    def before_adstart(_cpu, _address, _width, value):
        if not value & ADSTART:
            return
        try:
            require(read(DMA1_CCR2) & EN and not read(ADC1_CR) & ADSTART,
                    "ожидался взведённый DMA2 до ADSTART")
            ring = read(DMA1_CMAR2)
            for event in range(1, WARMUP + 1):
                stage = "до ADSTART, TIM6 #{}".format(event)
                step(event, stage)
                for port in (ADC1_EVENT, ADC2_EVENT, ADC1_DR, ADC2_DR, ADC_CDR):
                    check(port, 0, stage)
                check(DMA1_CNDTR2, RING_WORDS, stage)
                require(read(DMA1_ISR) & ADC_FLAGS == 0, stage + ": выставлен флаг ADC DMA")
                check_ring(ring, stage)
            pre_start.append(ring)
        except AssertionError as error:
            failures.append(str(error))

    # Точка наблюдения Renode срабатывает до применения записи ADC1_CR.
    # В этот момент прошивка уже взвела DMA, а ADC ещё не принимает TRGO.
    bus.AddWatchpointHook(ADC1_CR, SysbusAccessWidth.DoubleWord, Access.Write, before_adstart)
    try:
        ring = boot(bus)
    finally:
        bus.RemoveAllWatchpointHooks(ADC1_CR)
    require(not failures, "; ".join(failures))
    require(pre_start == [ring], "не пройдено окно между CCR2.EN и ADSTART")

    for index in range(2 * RING_WORDS):
        event = WARMUP + index + 1
        stage = "TIM6 #{}, слово ADC #{}".format(event, index + 1)
        drive = step(event, stage)
        # За два оборота метка event монотонна. Первый и второй обороты
        # имеют ту же фазу LUT, но различаются в каждом сохранённом слове.
        a = 128 + drive // 8 + event
        b = 3071 - drive // 8 + event
        word = a | (b << 16)
        check(ADC1_EVENT, event, stage)
        check(ADC2_EVENT, event, stage)
        check(ADC1_DR, a, stage)
        check(ADC2_DR, b, stage)
        check(ADC_CDR, word, stage)

        slot = index % RING_WORDS
        expected[slot] = word
        check_ring(ring, stage)
        remaining = RING_WORDS - (slot + 1) % RING_WORDS
        check(DMA1_CNDTR2, remaining, stage)
        flag = {BLOCK_LEN: HT, RING_WORDS: TC}.get(remaining, 0)
        isr = read(DMA1_ISR)
        require(isr & ADC_FLAGS == flag, "{}: ISR 0x{:02x}, ожидалось 0x{:02x}".format(
            stage, isr & ADC_FLAGS, flag))
        if flag:
            dma_irq(machine, flag, pending=isr & 0x0f)

    print("LVDT TIM6 SAMPLING PASS ({} DAC-only updates; {} CDR words, HT/TC at 128/256/384/512)".format(
        WARMUP, 2 * RING_WORDS))


def mc_run_tim6_sampling():
    try:
        run_tim6_sampling()
    except AssertionError as error:
        print("LVDT TIM6 SAMPLING FAIL: {}".format(error))
