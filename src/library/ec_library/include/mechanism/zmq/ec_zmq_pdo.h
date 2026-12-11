#ifndef __EC_ZMQ_PDO__
#define __EC_ZMQ_PDO__

#include<shm_types.hpp>
#include "mechanism/zmq/ec_zmq_context.h"

class EcZmqClient {
    public:
        static EcZmqClient& instance()
        {
            static EcZmqClient value;
            return value;
        }
    
        EcZmqClient(const EcZmqClient&) = delete;
        EcZmqClient& operator=(const EcZmqClient&) = delete;
    
        EcZmqClient(EcZmqClient&&) = delete;
        EcZmqClient& operator=(EcZmqClient&&) = delete;
    
        void initialize(std::string subscriber_uri,std::string dealer_uri);
        void stop();

        template<typename Dispatch>
        void recv(Dispatch&& dispatch_to_slave)
        {
            if (!_subscriber)
                throw std::runtime_error("subscriber not initialized");

            while (true) {
                zmq::message_t id_frame;
                zmq::message_t payload_size_frame;
                zmq::message_t payload_frame;

                // Frame 1: IDs.
                if (!_subscriber->recv(id_frame, zmq::recv_flags::dontwait))
                    break;
                if (!id_frame.more())
                    continue;

                // Frame 2: one size per ID.
                if (!_subscriber->recv(payload_size_frame, zmq::recv_flags::none))
                    return;
                if (!payload_size_frame.more())
                    continue;

                // Frame 3: concatenated payload bytes.
                if (!_subscriber->recv(payload_frame, zmq::recv_flags::none))
                    return;
                if (payload_frame.more())
                    continue;

                if (id_frame.size() == 0 ||
                    id_frame.size() % sizeof(std::uint32_t) != 0 ||
                    payload_size_frame.size() % sizeof(std::uint32_t) != 0)
                    continue;

                const std::size_t id_count =
                    id_frame.size() / sizeof(std::uint32_t);
                const std::size_t payload_size_count =
                    payload_size_frame.size() / sizeof(std::uint32_t);

                std::vector<std::uint32_t> slave_ids(id_count);
                std::vector<std::uint32_t> payload_sizes(payload_size_count);

                std::memcpy(slave_ids.data(), id_frame.data(), id_frame.size());
                std::memcpy(payload_sizes.data(),
                            payload_size_frame.data(),
                            payload_size_frame.size());

                if (payload_sizes.size() != slave_ids.size())
                    continue;

                const auto* payload =
                    static_cast<const std::uint8_t*>(payload_frame.data());

                // Check all sizes before dispatching any PDO.
                std::size_t total_size = 0;
                bool valid = true;

                for (const std::uint32_t size : payload_sizes) {
                    if (size == 0 || size > payload_frame.size() - total_size) {
                        valid = false;
                        break;
                    }
                    total_size += size;
                }

                if (!valid || total_size != payload_frame.size())
                    continue;

                std::size_t offset = 0;

                for (std::size_t i = 0; i < slave_ids.size(); ++i) {
                    _zmq_sub_slot.slave_id = slave_ids[i];
                    _zmq_sub_slot.data = payload + offset;
                    _zmq_sub_slot.size = payload_sizes[i];

                    dispatch_to_slave(_zmq_sub_slot);
                    offset += payload_sizes[i];
                }
            }
        }

        template<typename ProtoPdo>
        int extract_rx_pdo(ProtoPdo& pb_rx_pdo)
        {
            const std::size_t frame_size = _zmq_sub_slot.size;

            if (_zmq_sub_slot.data == nullptr || frame_size <= PROTO_FRAME_HEADER_BYTES)
                return -1;

            const std::size_t payload_size = frame_size - PROTO_FRAME_HEADER_BYTES;

            if (payload_size > static_cast<std::size_t>(INT_MAX))
                return -1;

            pb_rx_pdo.Clear();

            if (!pb_rx_pdo.ParseFromArray(_zmq_sub_slot.data + PROTO_FRAME_HEADER_BYTES,static_cast<int>(payload_size)))
                return -1;

            return static_cast<int>(payload_size);
        }

        template<typename ProtoPdo>
        bool add_sample(std::uint32_t slave_id, const ProtoPdo& pb_tx_pdo)
        {
            const std::size_t payload_size = pb_tx_pdo.ByteSizeLong();

            if (payload_size == 0 ||
                payload_size > PROTO_MAX_BYTES - PROTO_FRAME_HEADER_BYTES ||
                payload_size > static_cast<std::size_t>(INT_MAX))
                return false;

            const std::size_t frame_size = PROTO_FRAME_HEADER_BYTES + payload_size;
            std::vector<std::uint8_t> frame(frame_size);

            const auto payload_u32 = static_cast<std::uint32_t>(payload_size);
            frame[0] = static_cast<std::uint8_t>( payload_u32        & 0xFFu);
            frame[1] = static_cast<std::uint8_t>((payload_u32 >>  8) & 0xFFu);
            frame[2] = static_cast<std::uint8_t>((payload_u32 >> 16) & 0xFFu);
            frame[3] = static_cast<std::uint8_t>((payload_u32 >> 24) & 0xFFu);

            if (!pb_tx_pdo.SerializeToArray(frame.data() + PROTO_FRAME_HEADER_BYTES,static_cast<int>(payload_size)))
                return false;

            _slave_id_v.push_back(slave_id);
            _payload_size_v.push_back(static_cast<std::uint32_t>(frame_size));
            _payload_v.insert(_payload_v.end(), frame.begin(), frame.end());
            return true;
        }

        bool send()
        {
            bool sent = false;

            if (_dealer && !_slave_id_v.empty() &&
                _slave_id_v.size() == _payload_size_v.size() &&
                !_payload_v.empty()){

                const auto more =
                    zmq::send_flags::sndmore | zmq::send_flags::dontwait;

                const std::size_t id_bytes =
                    _slave_id_v.size() * sizeof(std::uint32_t);

                
                const std::size_t size_bytes =
                    _payload_size_v.size() * sizeof(std::uint32_t);

                if(_dealer->send(zmq::buffer(_slave_id_v.data(), id_bytes), more)){
                    if(_dealer->send(zmq::buffer(_payload_size_v.data(), size_bytes), more)){
                        sent = _dealer->send(
                            zmq::buffer(_payload_v.data(), _payload_v.size()),
                            zmq::send_flags::dontwait).has_value();
                    }
                }
            }

            _slave_id_v.clear();
            _payload_size_v.clear();
            _payload_v.clear();
            return sent;
        }

    private:
        EcZmqClient();

        struct ZmqSubSlot {
            std::uint32_t slave_id{0};
            const std::uint8_t* data{nullptr};
            std::size_t size{0};
        };
        ZmqSubSlot _zmq_sub_slot = {};
        
        std::string _subscriber_uri = "";
        std::unique_ptr<zmq::socket_t> _subscriber;
        void init_subscriber(const std::string& subscriber_uri);
    
        zmq::message_t _zmq_deal_id,_zmq_deal_msg;
        std::string _dealer_uri = "";
        std::unique_ptr<zmq::socket_t> _dealer;
        void init_dealer( const std::string& dealer_uri);

        std::vector<std::uint32_t> _slave_id_v;
        std::vector<std::uint32_t> _payload_size_v;
        std::vector<std::uint8_t>  _payload_v;
};

inline EcZmqClient& zmq_client()
{
    return EcZmqClient::instance();
}

class EcZmqPdo
{
public:
    
    typedef std::shared_ptr<EcZmqPdo> Ptr;
    
    /**
    * @brief Constructor of EC_Client_PDO Class.
    * 
    * @param zmq_uri p_zmq_uri: ZMQ URI (TCP/UDP) for zmq communication for the PDO reading.
    */
    
    EcZmqPdo( int32_t id, uint32_t type, const std::string);
    
    EcZmqPdo(int32_t id, const std::string esc_name, const std::string);

    EcZmqPdo(const std::string);
    
    /**
    * @brief Destructor of EC_Client_PDO Class.
    * 
    */
    virtual ~EcZmqPdo(){
        
    };
        
    int read(void);
    int write(void);
    void init(void);
    int write_connect(void);
    int write_quit(void);

protected:    
    iit::advrf::Ec_slave_pdo pb_rx_pdos,  pb_tx_pdos;  
    std::string name;

    virtual void get_from_pb(void) = 0;
    virtual void set_to_pb(void) = 0;

private:
    int32_t _id; 
    uint32_t _type;
    std::string _esc_name,_zmq_uri;
    std::string _msg_id;
    std::string _id_str;
    zmq::message_t _zmq_msg_id,_zmq_msg;
};

#endif

