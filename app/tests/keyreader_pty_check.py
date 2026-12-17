import os, pty, sys, time
pid, fd = pty.fork()
if pid == 0:
    sys.path.insert(0, ".")
    from r1fight import real_runner as rr
    get, restore = rr.keyreader()
    print("READY", flush=True)
    out = []; t = time.time()
    while time.time() - t < 2:
        k = get()
        if k: out.append(k)
        time.sleep(0.005)
    restore(); print("GOT", out, flush=True); os._exit(0)
buf=b""
while b"READY" not in buf: buf += os.read(fd, 1024)
os.write(fd, b"\x1b[A1\x1b[D,"); time.sleep(0.3); os.write(fd, b"\x1b[A")
time.sleep(2.5)
print(os.read(fd, 4096).decode(errors="replace").strip())
