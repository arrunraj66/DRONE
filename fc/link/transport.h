// transport.h: how bytes get from the drone to the ground station and back (piece 39).
// MAVLink does not care what carries it. Today: UDP on this computer, and a memory pipe for the tests.
// Later on the real board: a serial port (a radio), with the same three lines of interface.
#pragma once
#include <cstddef>
#include <cstdint>
#include <deque>

struct Transport {
    virtual ~Transport() = default;
    virtual void   send(const uint8_t* data, size_t n) = 0;       // never blocks; a lost message is just lost
    virtual size_t recv(uint8_t* buf, size_t cap) = 0;            // whatever has arrived, 0 if nothing. Never blocks.
};

// Two ends of a pretend wire in memory. What one end sends, the other end receives. Used by the tests.
struct MemWire {
    std::deque<uint8_t> a_to_b, b_to_a;
    struct End : Transport {
        std::deque<uint8_t>* out;  std::deque<uint8_t>* in;
        End(std::deque<uint8_t>* o, std::deque<uint8_t>* i) : out(o), in(i) {}
        void send(const uint8_t* d, size_t n) override { out->insert(out->end(), d, d + n); }
        size_t recv(uint8_t* b, size_t cap) override {
            size_t k = 0;  while (k < cap && !in->empty()) { b[k++] = in->front();  in->pop_front(); }  return k;
        }
    };
    End a{&a_to_b, &b_to_a}, b{&b_to_a, &a_to_b};
};
