import socket
import select
import time
import threading
import fcntl
import struct
import queue

class TCPServer:
    def __init__(self):
        # Initialize server and client sockets
        self.server_socket = None
        self.client_sockets = {}
        # Message queue for incoming messages
        self.message_queue = queue.Queue()
        # Maximum number of clients allowed
        self.max_clients = 1
        # Current number of active connections
        self.active_connections = 0
        # Thread for accepting new connections
        self.accept_thread = None
        # Event to signal the server to stop
        self.stop_event = threading.Event()
        # Pipe for stopping the server
        self.stop_pipe_r, self.stop_pipe_w = socket.socketpair()
        self.stop_pipe_r.setblocking(0)
        self.stop_pipe_w.setblocking(0)

    def start(self, ip, port, max_clients=1, listen_count=1):
        # Set the maximum number of clients
        self.max_clients = max_clients
        # Create the server socket
        self.server_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.server_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server_socket.bind((ip, port))
        self.server_socket.listen(listen_count)
        self.server_socket.setblocking(0)
        print(f"Server started, listening on {ip}:{port}")

        # Start the thread for accepting connections
        self.accept_thread = threading.Thread(target=self.accept_connections, daemon=True)
        self.accept_thread.start()

    def accept_connections(self):
        # Accept new connections until the server is stopped
        while not self.stop_event.is_set():
            # Use select to monitor the server socket and the stop pipe
            readable, writable, exceptional = select.select([self.server_socket, self.stop_pipe_r] + list(self.client_sockets.keys()), [], [])
            for s in readable:
                if s == self.server_socket and self.active_connections < self.max_clients:
                    # Accept a new connection if the maximum number of clients is not reached
                    client_socket, client_address = s.accept()
                    client_socket.setblocking(0)
                    # pi-tv-hub: low latency. No Nagle delay, and a small send buffer so frames can't pile up unseen
                    # in the kernel (the video loop skips frames instead, see main.py).
                    try:
                        client_socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                        client_socket.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 256 * 1024)
                    except OSError:
                        pass
                    self.client_sockets[client_socket] = client_address
                    self.active_connections += 1
                    print(f"New connection from {client_address}, {self.active_connections} active connections.")
                elif s == self.server_socket and self.active_connections >= self.max_clients:
                    # Reject new connections if the maximum number of clients is reached
                    client_socket, client_address = s.accept()
                    client_socket.close()
                    print(f"Rejected connection from {client_address}, max connections ({self.max_clients}) reached.")
                elif s == self.stop_pipe_r:
                    # Stop the server if the stop pipe is read
                    self.stop_event.set()
                    break
                else:
                    if s not in self.client_sockets:
                        continue   # pi-tv-hub: already removed (e.g. by a failed send on another thread)
                    try:
                        # Receive data from the client
                        data = s.recv(1024)
                        if data:
                            client_address = self.client_sockets[s]
                            self.message_queue.put((client_address, data.decode('utf-8')))
                        else:
                            # Remove the client if no data is received
                            client_address = self.client_sockets[s]
                            print(client_address, "disconnected")
                            self.remove_client(s)
                    except OSError as e:
                        if e.errno == 9 or e.errno == 32:
                            # Handle broken pipe errors
                            client_address = self.client_sockets[s]
                            print(client_address, "disconnected")
                            self.remove_client(s)
                        else:
                            print(f"Unexpected error: {e}")
            for s in exceptional:
                # Handle exceptional conditions
                if s not in self.client_sockets:
                    continue
                client_address = self.client_sockets[s]
                print(client_address, "disconnected")
                self.remove_client(s)
        print("Closing accept_connections...")

    def stop_pipe(self):
        # Send a byte to the stop pipe to signal the server to stop
        self.stop_pipe_w.send(b'\x00')

    @staticmethod
    def send_blocking(sock, data, timeout=3.0):
        """pi-tv-hub: sendall for these non-blocking sockets. A big frame (HD video) doesn't fit the send buffer in
        one go, and sendall then fails with EAGAIN; wait for room instead, and give up only after `timeout`."""
        view = memoryview(data)
        end = time.time() + timeout
        while view:
            try:
                view = view[sock.send(view):]
            except BlockingIOError:
                left = end - time.time()
                if left <= 0:
                    raise socket.timeout("send timed out")
                select.select([], [sock], [], left)

    def send_to_all_client(self, message):
        # Send a message to all connected clients
        for client_socket in list(self.client_sockets.keys()):
            try:
                if isinstance(message, str):
                    encoded_message = message.encode('utf-8')
                else:
                    encoded_message = message
                self.send_blocking(client_socket, encoded_message)
            except socket.error as e:
                print(f"Error sending data to {self.client_sockets.get(client_socket)}: {e}")
                self.remove_client(client_socket)

    def send_to_client(self, client_address, message):
        # Send a message to a specific client
        for client_socket, addr in list(self.client_sockets.items()):
            if addr == client_address:
                try:
                    if isinstance(message, str):
                        encoded_message = message.encode('utf-8')
                    else:
                        encoded_message = message
                    self.send_blocking(client_socket, encoded_message)
                except socket.error as e:
                    print(f"Error sending data to {client_address}: {e}")
                    self.remove_client(client_socket)
                return
        print(f"Client at {client_address} not found.")

    def remove_client(self, client_socket):
        # Remove a client from the server
        if client_socket in self.client_sockets:
            del self.client_sockets[client_socket]
            client_socket.close()
            self.active_connections -= 1

    def close(self):
        # Close the server and all client connections
        self.stop_pipe()
        if self.accept_thread is not None:
            self.accept_thread.join()
        if self.server_socket is not None:
            self.server_socket.close()
        for s in list(self.client_sockets):
            s.close()
        self.client_sockets.clear()
        print("Server stopped.")

    def get_client_ips(self):
        # Get a list of IP addresses of connected clients
        return [addr[0] for addr in self.client_sockets.values()]

def get_interface_ip():
    # Get the IP address of the specified network interface
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    return socket.inet_ntoa(fcntl.ioctl(s.fileno(), 0x8915, struct.pack('256s', b'wlan0'[:15]))[20:24])

if __name__ == "__main__":
    server = TCPServer()
    ip = get_interface_ip()
    port = 12345
    server.start(ip, port)

    try:
        while True:
            # Process incoming messages
            while not server.message_queue.empty():
                client_address, message = server.message_queue.get()
                print(f"Received message from {client_address}: {message}")
                server.send_to_client(client_address, message)
    except KeyboardInterrupt:
        print("Server interrupted by user.")
    finally:
        server.close()