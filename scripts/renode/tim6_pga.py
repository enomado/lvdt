# -*- coding: utf-8 -*-
# Сценарий монитора Renode, загружается после dma_loss.py и tim6_sampling.py.

PGA_INPUT_PEAKS = 0x500003ec
WEAK_PEAKS, TRANSITION_PEAKS, HOT_PEAKS = (100, 180), (540, 900), (450, 250)
DOWN_TRANSITION_PEAKS = ((900, 100), (300, 950))
OLD_GAINS, MIXED_GAINS, RAISED_GAINS = (2, 2), (4, 2), (4, 4)
MIXED_GAIN_FLAG = 0x80  # Старший бит байта PGA A в --block-gains.


def run_tim6_pga(layout):
    tag_addr, tag_size, sequence_addr, _, _, frame_addr, frame_size = layout
    machine = monitor.Machine
    bus = machine.SystemBus
    read, write = bus.ReadDoubleWord, bus.WriteDoubleWord
    cpu = machine["sysbus.cpu"]
    # Счётчик должен обновляться на границах входа и возврата из IRQ.
    cpu.MaximumBlockSize = 1
    ring = boot(bus)
    empty = tuple(bus.ReadBytes(tag_addr, tag_size))
    initial_csrs = tuple(read(address) for address in OPAMP_CSR)
    require(pga_gains(initial_csrs) == OLD_GAINS
            and all(csr & OPAMP_ROUTE_MASK == OPAMP_ADC_PGA for csr in initial_csrs)
            and tuple(read(address) for address in OPAMP_CSR_WRITES) == (1, 1),
            "неверная начальная настройка OPAMP1/2")
    raised_csrs = tuple((csr & ~PGA_MASK) | (1 << PGA_SHIFT) for csr in initial_csrs)

    first = QUARANTINE + WINDOW
    mixed_block = first + 1
    hot_start = first + QUARANTINE + 1
    locked_hot_frame = first + QUARANTINE + WINDOW
    down_frame = locked_hot_frame + WINDOW
    locked_weak_frame = down_frame + QUARANTINE + WINDOW
    raise_again_frame = locked_weak_frame + WINDOW
    frame_blocks = (first, locked_hot_frame, down_frame, locked_weak_frame, raise_again_frame)
    boundary = first * BLOCK_LEN
    # Время модели — целые периоды TIM6 от TC блока 66. Записи CSR
    # происходят между 32-м и 33-м, затем между 34-м и 35-м update.
    before_a, before_b = boundary + 32, boundary + 34
    trace, hook_failures = [], []
    measured_blocks = (1, 2, 3, mixed_block, hot_start - 1, hot_start)
    irq_ticks, irq_costs = [], []
    expected_ring = [0] * RING_WORDS
    block_gains = set()

    def set_peaks(peaks):
        write(PGA_INPUT_PEAKS, peaks[0] | (peaks[1] << 16))

    def complete(event, peaks, gains):
        write(ADC_COMPLETE_PAIR, 1)
        drive = REFERENCE[(event - 2) % BLOCK_LEN]
        a, b = (max(0, min(4095, 2048 + int(round(drive * peak * gain / 2047.0))))
                for peak, gain in zip(peaks, gains))
        word = a | (b << 16)
        slot = (event - 1) % RING_WORDS
        remaining = RING_WORDS - event % RING_WORDS
        flag = {BLOCK_LEN: HT, RING_WORDS: TC}.get(remaining, 0)
        require(read(ADC1_EVENT) == read(ADC2_EVENT) == read(TIM6_STEP) == event,
                "TIM6 #{}: неверные номера событий ADC1/2".format(event))
        actual = read(ring + 4 * slot)
        require(read(ADC_CDR) == actual == word,
                "TIM6 #{}, кольцо[{}], PGA {}: 0x{:08x}, ожидалось 0x{:08x}".format(
                    event, slot, gains, actual, word))
        require(read(DMA1_CNDTR2) == remaining and read(DMA1_ISR) & ADC_FLAGS == flag,
                "TIM6 #{}: неверный CNDTR2 или граница HT/TC".format(event))
        expected_ring[slot] = word
        block_gains.add(gains)

    def step(event, peaks, gains):
        write(TIM6_STEP, 1)
        complete(event, peaks, gains)

    def check_pending(event):
        slot = (event - 1) % RING_WORDS
        previous = expected_ring[(slot - 1) % RING_WORDS]
        require(read(TIM6_STEP) == event
                and read(ADC1_EVENT) == read(ADC2_EVENT) == event - 1
                and read(ADC1_DR) == previous & 0xffff and read(ADC2_DR) == previous >> 16
                and read(ADC_CDR) == previous and read(ring + 4 * slot) == expected_ring[slot]
                and read(DMA1_CNDTR2) == RING_WORDS - slot
                and not read(DMA1_ISR) & ADC_FLAGS and not read(DMA_IRQ_LINE),
                "TIM6 #{}: изменились результаты ADC или DMA до готовности пары".format(event))

    def on_entry(_cpu, _address):
        event = read(TIM6_STEP)
        if event // BLOCK_LEN in measured_blocks:
            irq_ticks.append(cpu.ExecutedInstructions)
        trace.append(("IRQ12", event, read(DMA1_ISR) & ADC_FLAGS))

    def on_interrupt_begin(_interrupt):
        if len(irq_ticks) == 1:
            hook_failures.append("вложенное прерывание во время замера IRQ12")

    def on_interrupt_end(_interrupt):
        if len(irq_ticks) == 1:
            irq_ticks.append(cpu.ExecutedInstructions)

    def before_csr(_cpu, address, _width, value):
        try:
            channel = OPAMP_CSR.index(address)
            if read(TIM6_STEP) < mixed_block * BLOCK_LEN:
                start, end, gains = ((boundary, before_a, OLD_GAINS),
                                     (before_a, before_b, MIXED_GAINS))[channel]
                require(read(TIM6_STEP) == start and read(DMA1_ISR) & ADC_FLAGS == 0,
                        "OPAMP{} записан вне IRQ смены PGA после W1C".format(channel + 1))
                require(pga_gains(tuple(read(csr) for csr in OPAMP_CSR)) == gains,
                        "неверный порядок записей OPAMP1/2")
                last_complete = end if channel == 0 else end - 1
                for event in range(start + 1, last_complete + 1):
                    step(event, TRANSITION_PEAKS, gains)
                if channel == 1:
                    # Запись OPAMP2 вступит в силу, пока эта пара ещё преобразуется.
                    write(TIM6_STEP, 1)
                    check_pending(end)
            trace.append(("CSR", channel + 1, read(TIM6_STEP), value))
        except AssertionError as error:
            hook_failures.append(str(error))

    def frame_is(sequence, block):
        present = tuple(bus.ReadBytes(tag_addr, tag_size)) != empty
        require(present == bool(sequence) and (not present or read(sequence_addr) == sequence),
                "после блока #{}: ожидался latest {}".format(block, sequence or "None"))

    def hex_dump(address, size):
        return BitConverter.ToString(bus.ReadBytes(address, size)).replace("-", "")

    cpu.AddHook(read(cpu.VectorTableOffset + 4 * IRQ) & ~1, on_entry)
    cpu.AddHookAtInterruptBegin(on_interrupt_begin)
    cpu.AddHookAtInterruptEnd(on_interrupt_end)
    for csr in OPAMP_CSR:
        bus.AddWatchpointHook(csr, SysbusAccessWidth.DoubleWord, Access.Write, before_csr)

    expected_writes, expected_csrs = (1, 1), initial_csrs
    latest = 0
    for block in range(1, raise_again_frame + 1):
        gains = RAISED_GAINS if first < block <= down_frame else OLD_GAINS
        peaks = WEAK_PEAKS
        if first < block < hot_start:
            peaks = TRANSITION_PEAKS
        elif hot_start <= block <= down_frame:
            # При x4 пик A равен 1800 (выше 75% шкалы без клиппинга),
            # а пик B равен 1000 и сам по себе не требует смены PGA.
            peaks = HOT_PEAKS
        elif down_frame < block <= down_frame + QUARANTINE:
            # Оба перехода различимы в кольце и при случайном попадании в окно.
            peaks = DOWN_TRANSITION_PEAKS[block - down_frame - 1]
        set_peaks(peaks)
        start = before_b if block == mixed_block else (block - 1) * BLOCK_LEN
        end = block * BLOCK_LEN
        for event in range(start + 1, end + 1):
            step(event, peaks, gains)

        if block == mixed_block:
            data = bus.ReadBytes(ring, 4 * RING_WORDS)
            require(all(BitConverter.ToUInt32(data, 4 * index) == word
                        for index, word in enumerate(expected_ring)),
                    "блок #{}: повреждён порядок слов в кольце".format(block))
        if block == first:
            set_peaks(TRANSITION_PEAKS)
        flag = HT if block % 2 else TC
        half = ring if flag == HT else ring + 4 * BLOCK_LEN
        period = hex_dump(half, 4 * BLOCK_LEN)
        mixed = len(block_gains) > 1
        require(mixed == (block == mixed_block)
                and gains == pga_gains(tuple(read(csr) for csr in OPAMP_CSR)),
                "блок #{}: неожиданные ступени PGA {}".format(block, sorted(block_gains)))
        print("LVDT TIM6 PGA ADC BLOCK {} {} {} {}".format(
            block, gains[0] | (MIXED_GAIN_FLAG if mixed else 0), gains[1], period))
        # Пока IRQ №66 меняет CSR, complete уже запишет первые отсчёты №67.
        block_gains.clear()
        expected_trace = [("IRQ12", end, flag)]
        if block == first:
            expected_trace.extend([("CSR", 1, before_a, raised_csrs[0]),
                                   ("CSR", 2, before_b, raised_csrs[1])])
            expected_writes, expected_csrs = (2, 2), raised_csrs
        elif block == down_frame:
            expected_trace.extend([("CSR", 1, end, initial_csrs[0]),
                                   ("CSR", 2, end, initial_csrs[1])])
            expected_writes, expected_csrs = (3, 3), initial_csrs
        elif block == raise_again_frame:
            expected_trace.extend([("CSR", 1, end, raised_csrs[0]),
                                   ("CSR", 2, end, raised_csrs[1])])
            expected_writes, expected_csrs = (4, 4), raised_csrs
        run_for("0.0004")
        require(not hook_failures, " / ".join(hook_failures))
        require(trace == expected_trace,
                "блок #{}: события {}, ожидались {}".format(block, trace, expected_trace))
        if block in measured_blocks:
            require(len(irq_ticks) == 2 and irq_ticks[1] > irq_ticks[0],
                    "блок #{}: не измерен полный IRQ12: {}".format(block, irq_ticks))
            irq_costs.append("#{}={}".format(block, irq_ticks[1] - irq_ticks[0]))
            del irq_ticks[:]
        require(read(DMA1_IFCR) == flag and not read(DMA1_ISR) & ADC_FLAGS
                and not read(DMA_IRQ_LINE) and not read(NVIC_ISPR0) & IRQ12_BIT,
                "блок #{}: неверное подтверждение IRQ12".format(block))
        del trace[:]
        require(tuple(read(address) for address in OPAMP_CSR_WRITES) == expected_writes
                and tuple(read(address) for address in OPAMP_CSR) == expected_csrs,
                "блок #{}: неожиданные записи CSR".format(block))
        if block == first:
            check_pending(before_b)
            complete(before_b, TRANSITION_PEAKS, MIXED_GAINS)
        publishes = block in frame_blocks
        if publishes:
            latest = block
        frame_is(latest, block)
        if publishes:
            ratio = float(peaks[1] - peaks[0]) / sum(peaks)
            print("LVDT TIM6 PGA FRAME {} {} {} {} {:.9f} {} {}".format(
                block, block, gains[0], gains[1], ratio,
                hex_dump(frame_addr, frame_size), period))

    print("LVDT TIM6 PGA IRQ INSTRUCTIONS " + " ".join(irq_costs))
    print("LVDT TIM6 PGA PASS (TC #{}, A x4/B x2 at TIM6 #{}-{}, last pair completed after OPAMP2 write; "
          "HT #{}, next TC #{}, "
          "hold at block #{}, down at block #{}, hold at block #{}, up at block #{})".format(
              boundary, before_a + 1, before_b, mixed_block * BLOCK_LEN,
              (mixed_block + 1) * BLOCK_LEN, locked_hot_frame, down_frame,
              locked_weak_frame, raise_again_frame))


def mc_run_tim6_pga(layout):
    try:
        run_tim6_pga(map(int, layout.split()))
    except AssertionError as error:
        print("LVDT TIM6 PGA FAIL: {}".format(error))
