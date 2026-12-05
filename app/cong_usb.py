from serial.tools import list_ports


def chon_cong():
    ports = sorted(list_ports.comports(), key=lambda p: p.device)
    if not ports:
        raise ValueError("Chưa thấy cổng COM. Cắm cáp USB có truyền dữ liệu rồi mở lại.")
    for index, port in enumerate(ports, 1):
        print(f"  {index}. {port.device} — {port.description}")
    choice = input("Chọn số thứ tự hoặc tên COM của bo vừa cắm (Enter để hủy): ").strip()
    if not choice:
        return None
    for index, port in enumerate(ports, 1):
        if choice == str(index) or choice.upper() == port.device.upper():
            return port.device
    raise ValueError("Cổng đã chọn không nằm trong danh sách.")
