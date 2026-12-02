import socket


class UdpSender:
    def __init__(self, mode, dest, port):
        if mode not in ('unicast', 'broadcast'):
            raise ValueError(f'transport inconnu : {mode}')
        self.dest = (dest, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if mode == 'broadcast':
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)

    def send(self, data):
        return self.sock.sendto(data, self.dest)


class UdpReceiver:
    def __init__(self, port, iface=''):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        if iface:
            # n'ecoute QUE cette carte (ex. wlp3s0) : evite de recevoir
            # le meme broadcast par le Wi-Fi ET par l'Ethernet
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BINDTODEVICE, iface.encode())
        self.sock.bind(('', port))
        self.sock.setblocking(False)

    def poll(self):
        out = []
        while True:
            try:
                out.append(self.sock.recvfrom(65535))
            except BlockingIOError:
                return out
