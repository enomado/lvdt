# -*- coding: utf-8 -*-
# Сценарий монитора Renode, загружается после dma_loss.py.
from Antmicro.Renode.Peripherals.Bus import Access, SysbusAccessWidth

TIM6_STEP = 0x400013fc
DAC_DHR1, DAC_DOR1 = 0x50000808, 0x5000082c
DMA1_CNDTR1 = 0x4002000c
ADC1_DR, ADC2_DR, ADC_CDR = 0x50000040, 0x50000140, 0x5000030c
ADC1_EVENT, ADC2_EVENT = 0x500003f4, 0x500003f8
ADC_FLAGS = 0xf0
NVIC_ISPR0, IRQ12_BIT = 0xe000e200, 1 << 12

WARMUP = 3
RING_WORDS = 2 * BLOCK_LEN
LUT = tuple(2048 + value for value in REFERENCE)


def run_tim6_sampling():
    machine = monitor.Machine
    bus = machine.SystemBus
    read = bus.ReadDoubleWord
    write = bus.WriteDoubleWord

    def check(address, expected, stage):
        actual = read(address)
        require(actual == expected, "{}: 0x{:08x} = 0x{:x}, ожидалось 0x{:x}".format(
            stage, address, actual, expected))

    def step(event, stage):
        write(TIM6_STEP, 1)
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

    ccr = read(DMA1_CCR2)
    trace = []
    late_ht_event = WARMUP + 2 * RING_WORDS + BLOCK_LEN

    def irq_state():
        return read(DMA1_ISR) & ADC_FLAGS, read(DMA_IRQ_LINE)

    def on_entry(_cpu, _address):
        trace.append(("entry",) + irq_state())

    def before_ifcr(_cpu, _address, _width, value):
        if read(TIM6_STEP) == late_ht_event:
            # Маска IFCR уже вычислена из HT. Вторую половину переносим
            # пословно от TIM6 до применения W1C.
            for _ in range(BLOCK_LEN):
                write(TIM6_STEP, 1)
        trace.append(("W1C", value) + irq_state())
        if value == TE:
            # TE уже сбросил EN. Выключаем TEIE, пока TE ещё в ISR.
            write(DMA1_CCR2, read(DMA1_CCR2) & ~(TE >> 4))
            trace.append(("mask",) + irq_state())

    cpu = machine["sysbus.cpu"]
    # Нативный hook исключений Cortex-M сообщает внутренний код CPU.
    # Адрес из таблицы векторов ELF считает входы именно в DMA1_CH2.
    cpu.AddHook(read(cpu.VectorTableOffset + 4 * IRQ) & ~1, on_entry)
    bus.AddWatchpointHook(DMA1_IFCR, SysbusAccessWidth.DoubleWord, Access.Write, before_ifcr)

    def run_and_check(stage, events, state=(0, 0)):
        run_for("0.0004")
        require(trace == events, "{}: события IRQ {}, ожидались {}".format(stage, trace, events))
        del trace[:]
        require(irq_state() == state, "{}: ISR и линия {}, ожидались {}".format(
            stage, irq_state(), state))
        require(not read(NVIC_ISPR0) & IRQ12_BIT, stage + ": IRQ12 остался pending")

    def unmask(flag, stage):
        run_and_check(stage + ", разрешение снято", [], state=(flag, 0))
        write(DMA1_CCR2, read(DMA1_CCR2) | (flag >> 4))
        require(irq_state() == (flag, 1) and read(NVIC_ISPR0) & IRQ12_BIT,
                stage + ": разрешение уже установленного флага не подняло IRQ12")

    for index in range(2 * RING_WORDS):
        event = WARMUP + index + 1
        stage = "TIM6 #{}, слово ADC #{}".format(event, index + 1)
        slot = index % RING_WORDS
        remaining = RING_WORDS - (slot + 1) % RING_WORDS
        flag = {BLOCK_LEN: HT, RING_WORDS: TC}.get(remaining, 0)
        masked = flag and index >= RING_WORDS
        if masked:
            write(DMA1_CCR2, ccr & ~(flag >> 4))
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

        expected[slot] = word
        check_ring(ring, stage)
        check(DMA1_CNDTR2, remaining, stage)
        require(irq_state() == (flag, int(bool(flag and not masked))),
                "{}: неожиданные ISR и линия IRQ {}".format(stage, irq_state()))
        if flag:
            if masked:
                unmask(flag, stage)
            run_and_check(stage, [("entry", flag, 1), ("W1C", flag, flag, 1)])

    for _ in range(BLOCK_LEN):
        write(TIM6_STEP, 1)
    run_and_check("поздний TC", [
        ("entry", HT, 1), ("W1C", HT, HT | TC, 1),
        ("entry", TC, 1), ("W1C", TC, TC, 1),
    ])
    check(DMA1_CNDTR2, RING_WORDS, "после позднего TC")
    check(TIM6_STEP, WARMUP + 3 * RING_WORDS, "после позднего TC")
    run_and_check("после W1C для TC", [])

    write(DMA1_CCR2, ccr & ~(TE >> 4))
    write(DMA_INJECT, TE)
    require(not read(DMA1_CCR2) & EN, "ошибка переноса не сбросила EN")
    unmask(TE, "TE")
    run_and_check("TE", [
        ("entry", TE, 1), ("W1C", TE, TE, 1), ("mask", TE, 0),
    ])
    write(DMA1_CCR2, ccr & ~EN)
    run_and_check("после W1C для TE", [])

    print("LVDT TIM6 SAMPLING PASS ({} DAC-only updates; {} CDR words, HT/TC at 128/256/384/512; "
          "late TC re-entered IRQ12; HT/TC/TE masked and acknowledged; line idle after W1C)".format(
              WARMUP, 2 * RING_WORDS))


def mc_run_tim6_sampling():
    try:
        run_tim6_sampling()
    except AssertionError as error:
        print("LVDT TIM6 SAMPLING FAIL: {}".format(error))
