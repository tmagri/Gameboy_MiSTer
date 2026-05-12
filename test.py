import struct
def sgb_jump_payload(pc, nmi_handler):
    payload = bytearray([0] * 16)
    payload[0] = (0x12 << 3) + 1  # Command $12, length 1 packet = 0x91
    payload[1] = pc & 0xFF
    payload[2] = (pc >> 8) & 0xFF
    payload[3] = (pc >> 16) & 0xFF
    payload[4] = nmi_handler & 0xFF
    payload[5] = (nmi_handler >> 8) & 0xFF
    payload[6] = (nmi_handler >> 16) & 0xFF
    res = " ".join([f"{x:02X}" for x in payload])
    return res
print(sgb_jump_payload(0x001800, 0x000000))
