#ifndef PACKET_TRANSMIT_H
#define PACKET_TRANSMIT_H

#include <cstdint>
#include <cstring>
#include <cstddef>

template<typename TData, size_t FRAME_SIZE>
class PacketTransmit
{
private:
    static_assert(FRAME_SIZE >= 2, "");

    static constexpr size_t PAYLOAD_N = FRAME_SIZE - 1;
    static constexpr size_t NORMAL_FRAME_N = sizeof(TData) / PAYLOAD_N + (sizeof(TData) % PAYLOAD_N == 0 ? 0 : 1);
    static_assert(NORMAL_FRAME_N <= 0xFE, "");

    static constexpr uint8_t CHECKSUM_FRAME_ID = 0xFF;

public:
    struct __packed Frame
    {
        uint8_t id;
        uint8_t payload[PAYLOAD_N];
    };

    static_assert(sizeof(Frame) == FRAME_SIZE, "");

private:
    static uint8_t FrameID_FSM(uint8_t id)
    {
        switch (id)
        {
            case NORMAL_FRAME_N - 1:
                return CHECKSUM_FRAME_ID;

            case CHECKSUM_FRAME_ID:
                return 0;

            default:
                return id + 1;
        }
    }

public:
    class Transmitter
    {
    private:
        TData data{};
        uint8_t data_copy[PAYLOAD_N * NORMAL_FRAME_N]{};

        uint8_t id = 0;

    public:
        Transmitter()
        {
            Reset();
        }

        void Reset()
        {
            id = 0;
            std::memcpy(data_copy, &data, sizeof(TData));
        }

        Frame SendFrame()
        {
            id = FrameID_FSM(id);

            if (id == 0)
            {
                Reset();
            }

            return id == CHECKSUM_FRAME_ID ? MakeChecksumFrame() : MakeDataFrame(id);
        }

        void SetData(const TData& data)
        {
            this->data = data;
        }

    private:
        Frame MakeDataFrame(uint8_t id) const
        {
            Frame frame;
            frame.id = id;
            std::memcpy(frame.data, &data[id * PAYLOAD_N], PAYLOAD_N);
            return frame;
        }

        Frame MakeChecksumFrame() const
        {
            uint8_t checksum = 0;
            for (size_t i = 0; i < sizeof(data_copy); i++)
            {
                checksum ^= data_copy[i];
            }

            Frame frame;
            frame.id = id;
            frame.payload[0] = checksum;
            return frame;
        }
    };

    class Receiver
    {
    private:
        TData data{};
        uint8_t data_buf[PAYLOAD_N * NORMAL_FRAME_N]{};

        uint8_t last_id = CHECKSUM_FRAME_ID;

        bool ever_received = false;

    public:
        Receiver()
        {
        }

        void Reset()
        {
            last_id = CHECKSUM_FRAME_ID;
        }

        void ReceiveFrame(const Frame& frame)
        {
            if (frame.id == last_id)
            {
                return;
            }

            if (frame.id != FrameID_FSM(last_id))
            {
                Reset();
                return;
            }

            last_id = frame.id;
            if (frame.id == CHECKSUM_FRAME_ID)
            {
                uint8_t checksum_read = frame.payload[0];
                uint8_t checksum = 0;
                for (size_t i = 0; i < sizeof(TData); i++)
                {
                    checksum ^= data_buf[i];
                }

                if (checksum != checksum_read)
                {
                    Reset();
                    return;
                }

                std::memcpy(&data, data_buf, sizeof(TData));
                ever_received = true;
            }
            else
            {
                std::memcpy(&data_buf[frame.id * PAYLOAD_N], frame.payload, PAYLOAD_N);
            }
        }

        const TData& GetData() const
        {
            return data;
        }

        bool EverReceived() const
        {
            return ever_received;
        }
    };
};

#endif  // PACKET_TRANSMIT_H
