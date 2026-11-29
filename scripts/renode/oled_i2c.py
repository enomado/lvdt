# -*- coding: utf-8 -*-
# Модель I²C1 для записи в SSD1306 на STM32G4.
if request.IsInit:
    from Antmicro.Renode.Time import TimeDomainsManager

    CR1, CR2, ISR, ICR, TXDR = 0x00, 0x04, 0x18, 0x1c, 0x28
    PE, START, AUTOEND = 1, 1 << 13, 1 << 25
    TXE, TXIS, NACKF, STOPF, BUSY = 1, 2, 1 << 4, 1 << 5, 1 << 15
    # ControlRead/Write доступны сценарию Renode вне адресного пространства МК.
    NACK_START, HOLD_SECOND_CHUNK, RELEASE_NACK = 1, 2, 3
    HELD, COUNT, ATTEMPT_NS, ERROR_NS, LENGTH, BYTE = 4, 5, 6, 7, 8, 9
    HOLD_BUSY, HOLD_TXIS, RELEASE_FAULT, OUTCOME, START_COUNT = 10, 11, 12, 13, 14
    OK, NACK = 0, 1

    registers = {}
    trace = []
    starts = 0
    status = TXE
    fault = 0
    data_sent = False
    held = False
    polled = False
    busy_started = None

    def now_ns():
        return TimeDomainsManager.Instance.VirtualTimeStamp.TimeElapsed.TotalNanoseconds

elif request.IsUser:
    command = request.Offset
    argument = request.Value
    if command == NACK_START:
        fault = NACK_START
    elif command == HOLD_SECOND_CHUNK:
        fault = HOLD_SECOND_CHUNK
        data_sent = False
    elif command == RELEASE_NACK:
        assert fault == HOLD_SECOND_CHUNK and held and polled
        held = False
        fault = 0
        status = TXE | NACKF | STOPF
    elif command in (HOLD_BUSY, HOLD_TXIS):
        fault = command
    elif command == RELEASE_FAULT:
        assert fault in (HOLD_BUSY, HOLD_TXIS) and busy_started is None and not held
        fault = 0
    elif command == HELD:
        request.Value = int(busy_started is not None or (held and polled))
    elif command == COUNT:
        request.Value = len(trace)
    elif command == START_COUNT:
        request.Value = starts
    elif command == BYTE:
        request.Value = trace[argument >> 8][2][argument & 0xff]
    else:
        attempt_ns, error_ns, recorded_payload, outcome = trace[argument]
        request.Value = {ATTEMPT_NS: attempt_ns, ERROR_NS: error_ns,
                         LENGTH: len(recorded_payload), OUTCOME: outcome}[command]

elif request.IsRead:
    if request.Offset == ISR:
        if fault == HOLD_BUSY and registers.get(CR1, 0) & PE:
            # Занятость шины до START сохраняется после сброса PE.
            if busy_started is None:
                busy_started = now_ns()
            request.Value = status | BUSY
        else:
            request.Value = status
        if held:
            polled = True
    else:
        request.Value = registers.get(request.Offset, 0)

elif request.IsWrite:
    offset = request.Offset
    value = request.Value
    if offset == CR1:
        if registers.get(CR1, 0) & PE and not value & PE:
            if busy_started is not None:
                trace.append((busy_started, now_ns(), (), HOLD_BUSY))
                busy_started = None
            elif held:
                assert fault == HOLD_TXIS and polled and status == BUSY | TXE
                trace.append((started, now_ns(), tuple(payload), HOLD_TXIS))
            held = False
            polled = False
            status = TXE
            registers[CR2] = 0
        registers[CR1] = value
    elif offset == CR2 and value & START:
        # SADD=0x3c<<1, запись, 7 бит, AUTOEND без RELOAD.
        starts += 1
        assert registers.get(CR1, 0) & PE and status == TXE and fault != HOLD_BUSY
        assert value & 0x03001fff == AUTOEND | (0x3c << 1)
        length = (value >> 16) & 0xff
        assert 1 <= length <= 17
        registers[CR2] = value & ~START
        started = now_ns()
        payload = []
        if fault == NACK_START:
            fault = 0
            status = TXE | NACKF | STOPF
        elif fault == HOLD_TXIS or (fault == HOLD_SECOND_CHUNK and data_sent and length == 17):
            # START принят. TXIS появится только в обычном обмене.
            held = True
            polled = False
            status = BUSY | TXE
        else:
            status = BUSY | TXE | TXIS
    elif offset == TXDR:
        assert status & TXIS
        payload.append(value & 0xff)
        if len(payload) == length:
            data_sent |= payload[0] == 0x40
            status = TXE | STOPF
    elif offset == ICR:
        if status & STOPF and value & STOPF:
            nack = bool(status & NACKF)
            assert not nack or value & NACKF
            # Отсчёт паузы начинается при подтверждении NACK прошивкой.
            trace.append((started, now_ns() if nack else 0, tuple(payload), NACK if nack else OK))
        status &= ~(value & (NACKF | STOPF))
    elif offset != ISR:
        registers[offset] = value
