#include <iostream>
#include <vector>
#include <cstdint>
#include <iomanip>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <chrono>
#include <cmath>

using namespace std;
using Bytes = vector<uint8_t>;

// Modbus RTU CRC-16 (polynomial 0xA001).
uint16_t crc16(const Bytes& data) {
    uint16_t crc = 0xFFFF;
    for (uint8_t byte : data) {
        crc ^= byte;
        for (int i = 0; i < 8; ++i)
            crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
    }
    return crc;
}

void appendCRC(Bytes& frame) {
    uint16_t crc = crc16(frame);
    frame.push_back(static_cast<uint8_t>(crc & 0xFF));
    frame.push_back(static_cast<uint8_t>(crc >> 8));
}

bool validCRC(const Bytes& frame) {
    return frame.size() >= 4 && crc16(frame) == 0;
}

uint16_t readWord(const Bytes& frame, size_t offset) {
    return (static_cast<uint16_t>(frame[offset]) << 8) | frame[offset + 1];
}

void appendWord(Bytes& frame, uint16_t value) {
    frame.push_back(static_cast<uint8_t>(value >> 8));
    frame.push_back(static_cast<uint8_t>(value & 0xFF));
}

struct Reading {
    double voltage = 0;
    double current = 0;
    double power = 0;
    double energy = 0;
    int sample = 0;
};

// Illustrative Modbus register map (not a commercial meter's register map):
// register 0 = voltage x10; 1 = current x100;
// register 2 = power / 10 (10 W per count); 3 = cumulative energy x100 in kWh.
class SimulatedMeter {
    double energyKWh = 12.34;
public:
    Bytes respond(const Bytes& request, int cycle) {
        if (request.size() != 8 || !validCRC(request) ||
            request[0] != 1 || request[1] != 3 ||
            readWord(request, 2) != 0 || readWord(request, 4) != 4)
            return {};

        double voltage = 230.0 + ((cycle % 3) - 1) * 1.5;
        double current = 1.20 + 0.05 * cycle;
        double power = voltage * current * 0.98; // assumed power factor
        energyKWh += power / 1000.0 / 3600.0;   // 1 simulated second

        Bytes response = {0x01, 0x03, 0x08};
        appendWord(response, static_cast<uint16_t>(lround(voltage * 10)));
        appendWord(response, static_cast<uint16_t>(lround(current * 100)));
        appendWord(response, static_cast<uint16_t>(lround(power / 10.0)));
        appendWord(response, static_cast<uint16_t>(lround(energyKWh * 100)));
        appendCRC(response);
        return response;
    }
};

mutex dataMutex;
condition_variable dataReady;
Reading latestReading;
bool ready = false;
bool finished = false;
int successfulReadings = 0;
int rejectedFrames = 0;

// Task 1: Modbus acquisition and CRC verification.
void acquisitionTask() {
    SimulatedMeter meter;
    for (int cycle = 1; cycle <= 5; ++cycle) {
        Bytes request = {0x01, 0x03, 0x00, 0x00, 0x00, 0x04};
        appendCRC(request);
        Bytes response = meter.respond(request, cycle);

        // Deliberate bit error in the third response.
        if (cycle == 3 && !response.empty())
            response[5] ^= 0x01;

        if (response.size() != 13 || !validCRC(response) ||
            response[0] != 1 || response[1] != 3 || response[2] != 8) {
            {
                lock_guard<mutex> lock(dataMutex);
                ++rejectedFrames;
            }
            cout << "[Acquisition] Sample " << cycle
                 << ": CRC/response error; discarded\n";
        } else {
            Reading reading;
            reading.voltage = readWord(response, 3) / 10.0;
            reading.current = readWord(response, 5) / 100.0;
            reading.power = readWord(response, 7) * 10.0;
            reading.energy = readWord(response, 9) / 100.0;
            reading.sample = cycle;

            {
                unique_lock<mutex> lock(dataMutex);
                // Wait until the previous sample has been consumed.
                dataReady.wait(lock, [] { return !ready; });
                latestReading = reading;
                ready = true;
                ++successfulReadings;
            }
            dataReady.notify_one();
        }
        this_thread::sleep_for(chrono::milliseconds(250));
    }
    {
        lock_guard<mutex> lock(dataMutex);
        finished = true;
    }
    dataReady.notify_all();
}

// Task 2: Process and display validated readings.
void processingDisplayTask() {
    while (true) {
        Reading reading;
        {
            unique_lock<mutex> lock(dataMutex);
            dataReady.wait(lock, [] { return ready || finished; });
            if (!ready && finished)
                break;
            reading = latestReading;
            ready = false;
        }
        dataReady.notify_one();
        cout << fixed << setprecision(2)
             << "[Processing/Display] Sample " << reading.sample
             << " | Voltage=" << reading.voltage << " V"
             << " | Current=" << reading.current << " A"
             << " | Power=" << reading.power << " W"
             << " | Energy=" << reading.energy << " kWh\n";
    }
}

int main() {
    // CRC-16/MODBUS known check vector: ASCII "123456789" => 0x4B37.
    if (crc16(Bytes{'1','2','3','4','5','6','7','8','9'}) != 0x4B37) {
        cerr << "CRC reference check failed\n";
        return 1;
    }

    cout << "INDUSTRIAL ENERGY MONITORING SYSTEM - PC SIMULATION\n"
         << "Modbus RTU | CRC-16 | Concurrent tasks\n\n";

    Bytes request = {0x01, 0x03, 0x00, 0x00, 0x00, 0x04};
    appendCRC(request);
    cout << "Modbus request (hex): ";
    for (uint8_t byte : request)
        cout << hex << setw(2) << setfill('0') << unsigned(byte) << ' ';
    cout << dec << setfill(' ') << "\n\n";

    thread acquisition(acquisitionTask);
    thread processing(processingDisplayTask);
    acquisition.join();
    processing.join();

    cout << "\nFINAL SUMMARY: " << successfulReadings
         << " valid readings, " << rejectedFrames << " rejected frames\n";
    if (successfulReadings == 4 && rejectedFrames == 1) {
        cout << "ALL TESTS PASSED\n";
        return 0;
    }
    cout << "CHECK RESULTS\n";
    return 1;
}
