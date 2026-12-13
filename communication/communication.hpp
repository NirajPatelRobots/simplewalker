/* generic communication for simplewalker 
MessageInbox and MessageOutbox have generic InboxInterface or OutboxInterface
    and templated message type.
Communicator is interface class, subclassed into different communications methods
October 2022
TODO:
    what if payload_len != inbox->msg_len
    there's gotta be a better (safer?) way to do this char setting stuff
    custom exception, build option for removing exceptions
    Way of reporting errors besides cout
    Communicator send<T>(int16_t msgID, T &message)?
*/
#ifndef SIMPLEWALKER_COMM_HPP
#define SIMPLEWALKER_COMM_HPP

#include <cassert>
#include <deque>
#include <iostream>
#include <vector>
#include "stdint.h"
using std::deque, std::string, std::to_string;


const uint16_t HEADER_SIZE = 4;
const int16_t COMM_STDOUT = 0xEFF0, COMM_STDERR = 0xEFF1;
class InboxInterface;
class OutboxInterface;


// Communicator interface class works with MessageBoxes, subclasses are implementations of communication
class Communicator {
protected:
    unsigned int num_bad_bytes_out_;
    std::vector<InboxInterface *> inboxes;
    std::string name_;
    deque<char> instream;
    InboxInterface *parse_buffer_inbox();
    virtual bool receive_bytes() = 0; // implement rx. called by receive_messages(). false means no data was read.
public:
    std::vector<uint8_t> unexpected_bytes_in;
    const unsigned int &num_bad_bytes_out;
    const std::string &name;
    Communicator(const std::string &_name)
    : num_bad_bytes_out_(0), inboxes(), name_(_name), instream(), unexpected_bytes_in(),
      num_bad_bytes_out(num_bad_bytes_out_), name(name_) {}

    bool add_inbox(InboxInterface *new_inbox);
    inline const std::vector<InboxInterface *> &get_inboxes() const {return inboxes;}
    bool id_is_registered(int16_t query_id) const;
    InboxInterface *get_inbox(int16_t query_id) const;
    void clear_all_messages();
    void flush_message_queue(int num_to_discard = 3, bool print_wait_message = false);
    void print_unexpected_bytes(bool do_ascii = true);
    void receive_messages();
    int sendStr(int16_t msgID, std::string_view str);
    virtual int send(const OutboxInterface &outbox) = 0; //return 0 on success
    virtual ~Communicator() = default;
};


class InboxInterface {
public:
    InboxInterface(int16_t _msgID, uint16_t _msg_len, Communicator &communicator) :
        comm(communicator), msgID(_msgID), msg_len(_msg_len) {
        if (!comm.add_inbox(this)) {throw std::invalid_argument("message ID already registered");}
    }
    Communicator &comm;
    const int16_t msgID;
    const uint16_t msg_len;  // including header
    virtual void set_message(deque<char>::iterator data_start, deque<char>::iterator data_end) = 0;
    virtual void clear() = 0;
    virtual int num_available() { return 0;}
    virtual ~InboxInterface() = default;
};


template <typename T>
class MessageInbox : public InboxInterface {
protected:
    deque<T> messages;
public:
    MessageInbox(int16_t _msgID, Communicator &communicator)
        : InboxInterface(_msgID, BODY_SIZE + HEADER_SIZE, communicator), messages() {}
    /* sets message_out if a message is available.
    Returns the number of messages available after the set, return < 0 is failure */
    int get_newest(T &message_out) {
        if (num_available() > 0) {
            message_out = messages.back();
            messages.pop_back();
            return num_available();
        }
        return -1;
    }
    // Receive a new message. Only called by communicator. Can throw std::logic_error
    void set_message(deque<char>::iterator data_start, deque<char>::iterator data_end) override {
        if (data_end - data_start != BODY_SIZE)
            throw std::logic_error("INBOX ERROR: expected size=" + to_string(BODY_SIZE) + " data size=" + to_string(data_end - data_start));
        messages.emplace_back();
        for (size_t i = 0; i < BODY_SIZE; i++) {
            ((char*)&messages.back())[i] = *(data_start + i);
        }
    }
    void set(const T& message) {
        messages.push_back(message);
    }
    void clear() override {messages.clear();}
    int num_available() override {return messages.size();}
    const constexpr static size_t BODY_SIZE = sizeof(T) / sizeof(char);
};


class StrInbox : public InboxInterface {
protected:
    deque<std::string> messages;
public:
    StrInbox(const int16_t _msgID, Communicator &communicator)
        : InboxInterface(_msgID, HEADER_SIZE, communicator), messages() {}
    /* sets message_out if a message is available.
    Returns the number of messages available after the set, return < 0 is failure */
    int get_newest(std::string &rx_str);
    // Receive a new message. Only called by communicator. Can throw std::logic_error
    void set_message(deque<char>::iterator data_start, deque<char>::iterator data_end) override;
    int num_available() override {return messages.size();}
    void clear() override {messages.clear();}
};


class OutboxInterface {
public:
    OutboxInterface(int16_t _msgID, uint16_t _msg_len) :
        msgID(_msgID), msg_len(_msg_len) {}
    const char* header_start() const {return (const char*)(&msgID);}
    const int16_t msgID;
    const uint16_t msg_len;  // including header
};
static_assert(sizeof(OutboxInterface) / sizeof(char) == HEADER_SIZE);


template <typename T>
class MessageOutbox {
public:
    const OutboxInterface interface;
    T message;
    Communicator &comm;
    MessageOutbox(const int16_t _msgID, Communicator &communicator)
        : interface(_msgID, BODY_SIZE + HEADER_SIZE), message(), comm(communicator) {
        assert(this->interface.header_start() + HEADER_SIZE == (char*)(&(this->message)));
    }
    int send() {return comm.send(interface);}
    int send(const T &message_value) {message = message_value; return send();}
    const constexpr static size_t BODY_SIZE = sizeof(T) / sizeof(char);
};


// Minimal Communicator subclass example
class LoopbackCommunicator : public Communicator {
public:
    explicit LoopbackCommunicator(const std::string &name) : Communicator(name) {}
    int send(const OutboxInterface &outbox) override {
        for (size_t i=0; i < outbox.msg_len; i++)
            instream.push_back(outbox.header_start()[i]);
        return 0;  // success
    }
    bool receive_bytes() override {return !instream.empty();}
};

#endif
