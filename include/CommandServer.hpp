#pragma once
// Line-based TCP server used by the state machine.
//
// One client at a time. Every message is one text line ending with '\n', in both directions.
// A background thread reads the client and queues each received line; when the client goes away it
// queues "DISCONNECTED" and waits for the next client (which queues "CONNECTED").
// Pop() takes the next line with a timeout, so the caller can keep checking its own stop flag.

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <iostream>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0  // macOS: SO_NOSIGPIPE is set on the socket instead
#endif

namespace KinovaLiralab
{
    class CommandServer
    {
    public:
        explicit CommandServer(uint16_t port)
        {
            _server = socket(AF_INET, SOCK_STREAM, 0);
            if (_server < 0) { perror("CommandServer socket"); return; }
            int opt = 1;
            setsockopt(_server, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

            sockaddr_in addr{};
            addr.sin_family = AF_INET;
            addr.sin_addr.s_addr = INADDR_ANY;
            addr.sin_port = htons(port);
            if (bind(_server, (sockaddr*)&addr, sizeof(addr)) < 0) { perror("CommandServer bind"); return; }
            if (listen(_server, 1) < 0) { perror("CommandServer listen"); return; }
            std::cout << "[CommandServer] listening on port " << port << std::endl;
            _thread = std::thread([this] { AcceptLoop(); });
        }

        ~CommandServer() { Close(); }

        // Send one line ('\n' is added). Returns false if no client is connected or the send fails.
        bool Send(const std::string& line)
        {
            std::lock_guard<std::mutex> lock(_sendMutex);
            int c = _client.load();
            if (c < 0) return false;
            std::string data = line + "\n";
            size_t sent = 0;
            while (sent < data.size())
            {
                ssize_t n = send(c, data.data() + sent, data.size() - sent, MSG_NOSIGNAL);
                if (n <= 0) return false;
                sent += static_cast<size_t>(n);
            }
            return true;
        }

        // Next received line, or nullopt after the timeout.
        std::optional<std::string> Pop(std::chrono::milliseconds timeout)
        {
            std::unique_lock<std::mutex> lock(_qMutex);
            if (!_qCv.wait_for(lock, timeout, [this] { return !_queue.empty(); })) return std::nullopt;
            std::string line = std::move(_queue.front());
            _queue.pop_front();
            return line;
        }

        bool HasClient() const { return _client.load() >= 0; }

        void Close()
        {
            if (_closing.exchange(true)) return;
            if (_thread.joinable()) _thread.join();
            if (_server >= 0) close(_server);
            _server = -1;
        }

    private:
        void Push(std::string line)
        {
            {
                std::lock_guard<std::mutex> lock(_qMutex);
                _queue.push_back(std::move(line));
            }
            _qCv.notify_one();
        }

        void AcceptLoop()
        {
            while (!_closing)
            {
                pollfd ps{_server, POLLIN, 0};
                if (poll(&ps, 1, 200) <= 0) continue;
                int c = accept(_server, nullptr, nullptr);
                if (c < 0) continue;

                int one = 1;
                setsockopt(c, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
#ifdef SO_NOSIGPIPE
                setsockopt(c, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#endif
                _client = c;
                std::cout << "[CommandServer] client connected" << std::endl;
                Push("CONNECTED");

                std::string buffer;
                char tmp[4096];
                while (!_closing)
                {
                    pollfd pc{c, POLLIN, 0};
                    int r = poll(&pc, 1, 200);
                    if (r == 0) continue;
                    if (r < 0) break;
                    ssize_t n = recv(c, tmp, sizeof(tmp), 0);
                    if (n <= 0) break;
                    buffer.append(tmp, static_cast<size_t>(n));

                    size_t pos;
                    while ((pos = buffer.find('\n')) != std::string::npos)
                    {
                        std::string line = buffer.substr(0, pos);
                        buffer.erase(0, pos + 1);
                        if (!line.empty() && line.back() == '\r') line.pop_back();
                        if (!line.empty()) Push(line);
                    }
                }

                {
                    std::lock_guard<std::mutex> lock(_sendMutex);
                    _client = -1;
                    close(c);
                }
                if (!_closing)
                {
                    std::cout << "[CommandServer] client disconnected" << std::endl;
                    Push("DISCONNECTED");
                }
            }
        }

        int _server = -1;
        std::atomic<int> _client{-1};
        std::atomic<bool> _closing{false};
        std::thread _thread;
        std::mutex _qMutex, _sendMutex;
        std::condition_variable _qCv;
        std::deque<std::string> _queue;
    };
}
