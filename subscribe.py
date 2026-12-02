import socket, struct, json

  PORT = 5005
  s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
  s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
  s.bind(("0.0.0.0", PORT))
  print(f"listening udp {PORT} ...")

  while True:
      data, addr = s.recvfrom(65535)
      if len(data) < 5:
          print("short packet", len(data), addr)
          continue

      ftype = data[0]
      length = struct.unpack_from("<I", data, 1)[0]
      payload = data[5:5 + length]

      print(f"from {addr}  type=0x{ftype:02X}  len={length}  total={len(data)}")
      if ftype != 0x06:
          print("  (不是航迹帧，忽略)")
          continue

      try:
          text = payload.decode("utf-8")
          obj = json.loads(text)
          print(f"  speed={obj.get('speed')}  waypoints={len(obj.get('waypoints', []))}")
          print("  raw:", text)
          with open("received_path.json", "w", encoding="utf-8") as f:
              f.write(text)
      except Exception as e:
          print("  解析失败:", e)