# -*- coding: utf-8 -*-
# Сценарий выполняется в Python монитора Renode.
from math import pi, sin

from System import BitConverter

ADC1_CR = 0x50000008
ADSTART = 1 << 2
ADC_STARTUP_FAULTS = 0x500003fc  # Диагностический порт модели.
STARTUP_STAGES = ("ADC12_CCR", "ADCAL", "ADEN до конца ADCAL", "ADSTART", "DMA до ADSTART")

DMA1_ISR = 0x40020000
DMA1_IFCR = DMA1_ISR + 0x04
DMA1_CCR2 = DMA1_ISR + 0x1c
DMA1_CNDTR2 = DMA1_CCR2 + 4
DMA1_CMAR2 = DMA1_CCR2 + 12
DMA_INJECT = DMA1_ISR + 0x100
DMA_IRQ_LINE = DMA1_ISR + 0x108
DMA_INPUT = DMA1_ISR + 0x200
LATE_TC = 1 << 8
EN = 1
TC, HT, TE = 0x20, 0x40, 0x80
IRQ = 16 + 12  # Номер исключения Cortex-M для DMA1_CH2.

OPAMP_CSR = (0x40010300, 0x40010304)
OPAMP_CSR_WRITES = (0x400103f0, 0x400103f4)  # Диагностические порты модели.
PGA_SHIFT = 14
PGA_MASK = 0x1f << PGA_SHIFT
OPAMP_ROUTE_MASK = 0x16d  # OPAINTOEN, VM_SEL, VP_SEL, OPAEN.
OPAMP_ADC_PGA = 0x145    # Внутренний ADC, PGA, VINP1, OPAMP включён.

BLOCK_LEN = 128
WINDOW = 64
QUARANTINE = 2
PARTIAL = WINDOW - 2  # Следующее событие после частичного окна — HT.


def require(condition, message):
    if not condition:
        raise AssertionError(message)


def pga_gains(csrs):
    codes = tuple((csr & PGA_MASK) >> PGA_SHIFT for csr in csrs)
    require(all(code <= 5 for code in codes), "неожиданный режим PGA_GAIN: {}".format(codes))
    return tuple(2 << code for code in codes)


def run_for(seconds):
    monitor.Parse('emulation RunFor "' + seconds + '"')


def boot(bus):
    # Сброс PWR: Range1 без boost. Остальные регистры PWR хранятся в памяти.
    bus.WriteDoubleWord(0x40007000, 0x0200)  # CR1.VOS = Range1
    bus.WriteDoubleWord(0x40007080, 0x0100)  # CR5.R1MODE = normal
    run_for("0.002")
    faults = bus.ReadDoubleWord(ADC_STARTUP_FAULTS)
    require(faults == 0, "нарушен порядок или настройка запуска: " + ", ".join(
        stage for bit, stage in enumerate(STARTUP_STAGES) if faults & (1 << bit)))
    require(bus.ReadDoubleWord(ADC1_CR) & ADSTART, "ADC1 не ждёт TIM6_TRGO")
    require((bus.ReadDoubleWord(DMA1_CCR2) & 0xf) == 0xf, "DMA1_CH2 не взведён")
    require(bus.ReadDoubleWord(DMA1_CNDTR2) == 2 * BLOCK_LEN, "неверный размер кольца DMA")
    require(bus.ReadDoubleWord(DMA1_ISR) == 0, "при запуске остались флаги DMA")
    ring = bus.ReadDoubleWord(DMA1_CMAR2)
    require(0x20000000 <= ring <= 0x20020000 - 8 * BLOCK_LEN, "CMAR2 вне SRAM")
    return ring


SINE = [sin(2 * pi * k / BLOCK_LEN) for k in range(BLOCK_LEN)]
REFERENCE = [int(round(2047 * value)) for value in SINE]


def stage_period(bus, amplitudes):
    a, b = ([int(round(amplitude * value)) for value in SINE] for amplitude in amplitudes)
    for k, (delta_a, delta_b) in enumerate(zip(a, b)):
        word = (2048 + delta_a) | ((2048 + delta_b) << 16)
        bus.WriteDoubleWord(DMA_INPUT + 4 * k, word)
    return tuple(sum(delta * ref for delta, ref in zip(channel, REFERENCE)) for channel in (a, b))


def service_dma_irq(bus, ack, pending=0):
    run_for("0.0004")
    # Чтение IFCR в стенде возвращает маску последней записи W1C.
    actual_ack = bus.ReadDoubleWord(DMA1_IFCR)
    actual_pending = bus.ReadDoubleWord(DMA1_ISR)
    require((actual_ack, actual_pending) == (ack, pending),
            "IFCR/ISR = {}/{}, ожидалось {}/{}".format(
                hex(int(actual_ack)), hex(int(actual_pending)), hex(ack), hex(pending)))


def run_dma_loss(layout, rtt_addr, stop_frame):
    tag_addr, tag_size, sequence_addr, i_addr, i_b_addr, frame_addr, frame_size = layout
    machine = monitor.Machine
    bus = machine.SystemBus

    def boot_for_manual_irq():
        ring = boot(bus)
        # Эти сценарии читают SRAM между двумя входами даже при ожидающем TC.
        bus.WriteDoubleWord(DMA_IRQ_LINE, 0)
        return ring

    ring = boot_for_manual_irq()

    # Начальное latest=None даёт значение дискриминанта из этого ELF.
    def tag():
        return tuple(bus.ReadBytes(tag_addr, tag_size))

    empty = tag()

    def no_frame(stage):
        require(tag() == empty, stage + ": доступен старый или преждевременный кадр")

    def frame(sequence, expected_i):
        require(tag() != empty, "нет кадра #{}".format(sequence))
        actual_sequence = bus.ReadDoubleWord(sequence_addr)
        require(actual_sequence == sequence,
                "номер кадра {}, ожидался {}".format(actual_sequence, sequence))
        actual_i = BitConverter.ToInt32(bus.ReadBytes(i_addr, 4), 0)
        require(actual_i == expected_i,
                "I канала A {}, ожидалось {} для кадра #{}".format(actual_i, expected_i, sequence))

    def stage_block(amplitude):
        return stage_period(bus, (amplitude, amplitude))[0]

    def irq(ack, pending=0):
        machine["sysbus.nvic"].SetPendingIRQ(IRQ)
        service_dma_irq(bus, ack, pending)

    def complete_half(flag):
        bus.WriteDoubleWord(DMA_INJECT, flag)
        irq(flag)

    def irq_during_copy(ack, transfers, pending=0):
        # Чтение из середины первой половины между проверками CNDTR2.
        watch_addr = ring + 4 * (BLOCK_LEN // 2)
        commands = "; ".join("bus.WriteDoubleWord({}, {})".format(DMA_INJECT, transfer)
                             for transfer in transfers)
        monitor.Parse('sysbus AddWatchpointHook {} DoubleWord Read '
                      '"bus = cpu.GetMachine().SystemBus; {}"'.format(watch_addr, commands))
        try:
            irq(ack, pending)
        finally:
            bus.RemoveAllWatchpointHooks(watch_addr)

    old_i = stage_block(1024)
    first = QUARANTINE + WINDOW
    before_loss = first + PARTIAL
    for sequence in range(1, before_loss + 1):
        complete_half(HT if sequence % 2 else TC)
        if sequence < first:
            no_frame("первое окно, блок {}".format(sequence))
        else:
            frame(first, old_i)

    bus.WriteDoubleWord(DMA_INJECT, HT | LATE_TC)
    irq(HT, pending=TC)
    no_frame("поздний TC")

    # TC сохранился после W1C и обслуживается отдельным IRQ. Оба карантинных
    # блока несут старый сигнал, чтобы заметить их попадание в новое окно.
    irq(TC)
    no_frame("первый карантинный блок")
    complete_half(HT)
    no_frame("второй карантинный блок")

    new_i = stage_block(-1024)
    for k in range(1, WINDOW + 1):
        complete_half(TC if k % 2 else HT)
        if k < WINDOW:
            no_frame("новое окно, блок {}".format(k))
    recovered = before_loss + QUARANTINE + WINDOW
    frame(recovered, new_i)

    # Первый восходящий канал SEGGER RTT: pBuffer, SizeOfBuffer, WrOff.
    require(tuple(bus.ReadBytes(rtt_addr, 10)) == tuple(map(ord, "SEGGER RTT")),
            "не найдена сигнатура RTT")
    require(bus.ReadDoubleWord(rtt_addr + 16) == 1, "ожидался один канал RTT")
    rtt_buffer = bus.ReadDoubleWord(rtt_addr + 28)
    rtt_size = bus.ReadDoubleWord(rtt_addr + 32)
    rtt_write = rtt_addr + 36
    before_te = bus.ReadDoubleWord(rtt_write)
    require(0 < before_te < rtt_size, "RTT не записал стартовые сообщения")

    # Следующая готовая половина — первая.
    bus.WriteDoubleWord(DMA_INJECT, HT)
    irq_during_copy(TE, (TE,))
    stopped_ccr = bus.ReadDoubleWord(DMA1_CCR2)
    require(stopped_ccr & EN == 0, "TE не отключил DMA1_CH2")
    no_frame("TE при копировании")

    after_te = bus.ReadDoubleWord(rtt_write)
    require(after_te < rtt_size, "неверный указатель записи RTT")
    packet = [bus.ReadByte(rtt_buffer + (before_te + k) % rtt_size)
              for k in range((after_te - before_te) % rtt_size)]
    actual = "".join("%02x" % int(byte) for byte in packet)
    require(actual == stop_frame, "пакет RTT после TE: {}, ожидался {}".format(actual, stop_frame))

    # За целое стартовое окно запросов DMA не должен выдать ни одного блока.
    stopped_count = bus.ReadDoubleWord(DMA1_CNDTR2)
    stopped_ring = tuple(bus.ReadBytes(ring, 8 * BLOCK_LEN))
    stage_block(1024)
    for k in range(first):
        bus.WriteDoubleWord(DMA_INJECT, TC if k % 2 == 0 else HT)
        run_for("0.0004")
        require(bus.ReadDoubleWord(DMA1_ISR) == 0, "остановленный DMA выставил флаг")
        require(bus.ReadDoubleWord(DMA1_CCR2) == stopped_ccr, "DMA взведён без сброса")
        require(bus.ReadDoubleWord(DMA1_CNDTR2) == stopped_count, "CNDTR2 изменился после TE")
        no_frame("до сброса")
    require(tuple(bus.ReadBytes(ring, 8 * BLOCK_LEN)) == stopped_ring,
            "остановленный DMA записал данные в кольцо")

    monitor.Parse("machine Reset")
    require(bus.ReadDoubleWord(DMA1_CCR2) == 0, "сброс не очистил CCR2")
    ring = boot_for_manual_irq()
    no_frame("после сброса")
    stage_block(-1024)
    for k in range(1, QUARANTINE + 1):
        complete_half(HT if k % 2 else TC)
        no_frame("стартовый карантин, блок {}".format(k))
    reset_i = stage_block(1024)
    for k in range(QUARANTINE + 1, first + 1):
        complete_half(HT if k % 2 else TC)
        if k < first:
            no_frame("окно после сброса, блок {}".format(k))
    frame(first, reset_i)

    print("LVDT DMA LOSS PASS (ADCAL -> ADEN, DMA armed before ADSTART; {} -> {}, TC preserved; "
          "TE acknowledged, RTT stop, {} requests blocked; reset -> {} after {} + {} blocks)".format(
              first, recovered, first, first, QUARANTINE, WINDOW))

    def read_csrs():
        return tuple(bus.ReadDoubleWord(address) for address in OPAMP_CSR)

    def csr_writes():
        return tuple(bus.ReadDoubleWord(address) for address in OPAMP_CSR_WRITES)

    def stage_inputs(input_peaks):
        # Уровни на входе выражены в отсчётах при единичном усилении.
        # Каждая форма масштабируется по только что прочитанной паре CSR.
        return stage_period(bus, tuple(peak * gain for peak, gain in zip(input_peaks, pga_gains(read_csrs()))))

    def read_hex(address, size):
        return BitConverter.ToString(bus.ReadBytes(address, size)).replace("-", "")

    def record_frame(prefix, block, sequence, expected_i, acquired_gains, expected_ratio):
        frame(sequence, expected_i[0])
        i_b = BitConverter.ToInt32(bus.ReadBytes(i_b_addr, 4), 0)
        require(i_b == expected_i[1], "кадр #{}: I канала B {}, ожидалось {}".format(
            sequence, i_b, expected_i[1]))
        # Хостовый GDB декодирует Rust-варианты и поля из этого снимка SRAM.
        print("{} {} {} {} {} {:.9f} {}".format(
            prefix, block, sequence, acquired_gains[0], acquired_gains[1],
            expected_ratio, read_hex(frame_addr, frame_size)))

    for block in range(first + 1, before_loss + 1):
        complete_half(HT if block % 2 else TC)
    frame(first, reset_i)

    bus.WriteDoubleWord(DMA_INJECT, HT)
    lap_start = bus.ReadDoubleWord(DMA1_CNDTR2)
    require(lap_start == BLOCK_LEN, "неверный CNDTR2 перед полным оборотом")
    # TC завершает вторую половину и перезагружает CNDTR2. Следующий HT
    # перезаписывает копируемую половину и возвращает исходный CNDTR2.
    stage_block(-1024)
    irq_during_copy(HT, (TC, HT), pending=HT | TC)
    require(bus.ReadDoubleWord(DMA1_CNDTR2) == lap_start,
            "полный оборот не вернул исходный CNDTR2")
    require(bus.ReadDoubleWord(DMA1_CCR2) & EN, "первый IRQ отключил DMA после оборота")
    no_frame("полный оборот при копировании")

    irq(HT | TC)
    require(bus.ReadDoubleWord(DMA1_CCR2) & EN, "подтверждение HT и TC отключило DMA")
    no_frame("отдельный IRQ с HT и TC")

    # Ни копия, ни оба блока оборота не приняты. Следующие TC и HT
    # несут карантинный сигнал с I противоположного знака.
    for k in range(QUARANTINE):
        complete_half(TC if k % 2 == 0 else HT)
        no_frame("карантин после полного оборота, блок {}".format(k + 1))
    fresh_i = stage_period(bus, (768, 1280))
    for k in range(WINDOW):
        complete_half(TC if k % 2 == 0 else HT)
        if k + 1 < WINDOW:
            no_frame("окно после полного оборота, блок {}".format(k + 1))
    record_frame("LVDT DMA LAP FRAME", recovered + 3, recovered, fresh_i, (2, 2), 0.25)

    def run_pga_scenario(lose_transition):
        monitor.Parse("machine Reset")
        pga_ring = boot_for_manual_irq()
        no_frame("перед сценарием PGA")
        initial_csrs = read_csrs()
        initial_gains = pga_gains(initial_csrs)
        require(initial_gains == (2, 2) and csr_writes() == (1, 1)
                and all(csr & OPAMP_ROUTE_MASK == OPAMP_ADC_PGA for csr in initial_csrs),
                "неверная начальная настройка OPAMP1/2 CSR: {}".format(initial_csrs))

        def accept_block(block, pending_tc=False):
            flag = HT if block % 2 else TC
            if not pending_tc:
                bus.WriteDoubleWord(DMA_INJECT, flag)
            else:
                require(bus.ReadDoubleWord(DMA1_ISR) == TC and flag == TC,
                        "ожидалась сохранённая вторая половина")
            if lose_transition:
                # Снимок кольца и CSR сделан до IRQ, который может изменить PGA.
                a, b = pga_gains(read_csrs())
                address = pga_ring + (4 * BLOCK_LEN if flag == TC else 0)
                data = read_hex(address, 4 * BLOCK_LEN)
            irq(flag)
            if lose_transition:
                print("LVDT ADC BLOCK {} {} {} {}".format(block, a, b, data))

        steady_peaks = (180, 100)
        expected_ratio = float(steady_peaks[1] - steady_peaks[0]) / sum(steady_peaks)
        weak_i = stage_inputs(steady_peaks)
        for block in range(1, first + 1):
            accept_block(block)
            if block < first:
                no_frame("слабый сигнал, блок {}".format(block))
                require(read_csrs() == initial_csrs and csr_writes() == (1, 1),
                        "CSR изменились до первого кадра, блок {}".format(block))

        raised_csrs = read_csrs()
        raised_gains = pga_gains(raised_csrs)
        require(csr_writes() == (2, 2) and raised_gains == (4, 4)
                and tuple(csr & ~PGA_MASK for csr in raised_csrs) ==
                tuple(csr & ~PGA_MASK for csr in initial_csrs),
                "в IRQ кадра #{} ожидалась одна запись новой ступени в каждый CSR".format(first))
        prefix = "LVDT PGA REPLAY FRAME" if lose_transition else "LVDT PGA FRAME"
        record_frame(prefix, first, first, weak_i, initial_gains, expected_ratio)

        # У переходных и карантинных блоков I обоих каналов отличаются от
        # свежего сигнала. Их попадание в окно изменит точную проекцию.
        stage_inputs((60, 400))
        lost = int(lose_transition)
        if lose_transition:
            # HT блока first + 1 устаревает при завершении следующего TC.
            # Сам TC уже перенёс вторую половину и остаётся для нового IRQ.
            bus.WriteDoubleWord(DMA_INJECT, HT | LATE_TC)
            irq(HT, pending=TC)
            no_frame("потеря первого переходного блока")

        transition_end = first + lost + QUARANTINE
        next_frame = transition_end + WINDOW
        for block in range(first + lost + 1, next_frame + 1):
            if block == transition_end + 1:
                fresh_i = stage_inputs(steady_peaks)
            accept_block(block, pending_tc=lose_transition and block == first + 2)
            require(read_csrs() == raised_csrs and csr_writes() == (2, 2),
                    "лишняя запись OPAMP CSR, блок {}".format(block))
            if block < next_frame:
                if lose_transition:
                    no_frame("восстановление после потери, блок {}".format(block))
                else:
                    frame(first, weak_i[0])
        record_frame(prefix, next_frame, next_frame - lost, fresh_i, raised_gains, expected_ratio)

    run_pga_scenario(lose_transition=False)
    run_pga_scenario(lose_transition=True)


def mc_run_dma_loss(layout, rtt, stop_frame):
    try:
        run_dma_loss(map(int, layout.split()), rtt, stop_frame)
    except AssertionError as error:
        print("LVDT DMA LOSS FAIL: {}".format(error))
