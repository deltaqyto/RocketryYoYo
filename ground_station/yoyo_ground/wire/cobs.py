"""Port of Core/cobsr.c / cobsr.h (Craig McQueen's Consistent Overhead Byte Stuffing, Reduced variant)"""


class CobsError(ValueError):
    """Malformed COBS/R block."""


def encode(data: bytes) -> bytes:
    """Port of cobsr_encode"""
    src_end = len(data)
    if src_end == 0:
        return b"\x01"

    out = bytearray(b"\x00")
    write = 1
    code_write = 0
    search_len = 1
    src_byte = 0
    read = 0

    while True:
        src_byte = data[read]
        read += 1
        if src_byte == 0:
            out[code_write] = search_len
            code_write = write
            write += 1
            out.append(0)
            search_len = 1
        else:
            out.append(src_byte)
            write += 1
            search_len += 1
            if read >= src_end:
                break
            if search_len == 0xFF:
                out[code_write] = search_len
                code_write = write
                write += 1
                out.append(0)
                search_len = 1
        if read >= src_end:
            break

    if src_byte < search_len:
        out[code_write] = search_len  # plain-COBS path
    else:
        out[code_write] = src_byte  # special COBS/R path
        write -= 1  # drop the final data byte
    return bytes(out[:write])


def decode(block: bytes) -> bytes:
    """Port of cobsr_decode"""
    out = bytearray()
    src_end = len(block)
    if src_end == 0:
        return b""

    read = 0
    while True:
        len_code = block[read]
        read += 1
        if len_code == 0:
            raise CobsError("zero byte in input")
        remaining = src_end - read
        if len_code - 1 < remaining:
            for _ in range(len_code - 1):
                b = block[read]
                read += 1
                if b == 0:
                    raise CobsError("zero byte in input")
                out.append(b)
            if len_code != 0xFF:
                out.append(0)
        else:
            for _ in range(remaining):
                b = block[read]
                read += 1
                if b == 0:
                    raise CobsError("zero byte in input")
                out.append(b)
            if len_code - 1 > remaining:
                out.append(len_code)
            break

    return bytes(out)


def split_blocks(stream: bytearray) -> list[bytes]:
    """Split a received byte stream into COBS/R blocks on the 0x00 delimiter"""
    blocks: list[bytes] = []
    start = 0
    for i, byte in enumerate(stream):
        if byte == 0:
            blocks.append(bytes(stream[start:i]))
            start = i + 1
    del stream[:start]
    return blocks
