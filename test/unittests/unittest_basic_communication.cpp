/* test generic communication for simplewalker
November 2022
TODO:
    define an equality comparator for test_struct_1
    mock communicator?
*/
#include <memory>
#include <gtest/gtest.h>
#include "communication.hpp"

struct test_struct_1 {
    uint16_t num_animals;
    int16_t confidence_counter;
    float dynamic_feedback;
    bool has_electricity;
};
const uint16_t test_ID_1 = 140;
const int size_1 = sizeof(test_struct_1) / sizeof(char);

test_struct_1 example_message() {
    return {.num_animals = 8, .confidence_counter = -2, .dynamic_feedback = 4.5, .has_electricity=true};
};

struct test_struct_2 {
    uint16_t true_readings;
    uint16_t false_readings;
    float static_feedback;
    bool is_luminous;
};
const uint16_t test_ID_2 = 3000;

struct nonaligned_struct {
    uint16_t num_samples;
    float water_level_m;
    bool should_polymerize;
};

class MockCommunicator : public Communicator {
public:
    explicit MockCommunicator(std::string name) : Communicator(name) {}
    ~MockCommunicator() override = default;
    //MOCK_METHOD(int, send, (const MessageBoxInterface &outbox, std::any message), (override));
};

class BasicCommunicationTest : public ::testing::Test {
protected:
    std::unique_ptr<LoopbackCommunicator> loopback_comm;
    test_struct_1 received_message;
    void SetUp() override {
        loopback_comm = std::make_unique<LoopbackCommunicator>("test_communicator");
        received_message = {0, 0, 0, false};
    }
};


TEST_F(BasicCommunicationTest, CreateInbox) {
    MessageInbox<test_struct_1> test_inbox_1(test_ID_1, *loopback_comm);
    EXPECT_EQ(test_ID_1, test_inbox_1.msgID);
    EXPECT_EQ(test_ID_1, loopback_comm->get_inboxes().at(0)->msgID);
    EXPECT_EQ(sizeof(test_struct_1) + HEADER_SIZE, test_inbox_1.msg_len);
    EXPECT_EQ(sizeof(test_struct_1) + HEADER_SIZE, loopback_comm->get_inboxes().at(0)->msg_len);
    EXPECT_EQ(test_inbox_1.BODY_SIZE + HEADER_SIZE, test_inbox_1.msg_len);
}

TEST_F(BasicCommunicationTest, InboxIsEmpty) {
    MessageInbox<test_struct_1> test_inbox_1(test_ID_1, *loopback_comm);
    EXPECT_EQ(0, test_inbox_1.num_available());
    EXPECT_EQ(-1, test_inbox_1.get_newest(received_message));

    EXPECT_EQ(0.0, received_message.dynamic_feedback);
    EXPECT_EQ(0, received_message.num_animals);
    EXPECT_FALSE(received_message.has_electricity);
    EXPECT_EQ(0, test_inbox_1.num_available());
}

TEST_F(BasicCommunicationTest, NoMultipleInboxSameID) {
    MessageInbox<test_struct_1> test_inbox_1(test_ID_1, *loopback_comm);
    EXPECT_THROW({
        MessageInbox<test_struct_1> test_inbox_2(test_ID_1, *loopback_comm);
    }, std::invalid_argument);
    EXPECT_THROW({
        MessageInbox<test_struct_2> test_inbox_2(test_ID_1, *loopback_comm);
    }, std::invalid_argument);
}

TEST_F(BasicCommunicationTest, InboxReceiveMessage) {
    MessageInbox<test_struct_1> test_inbox_1(test_ID_1, *loopback_comm);
    test_struct_1 test_message = example_message();
    deque<char> test_data{};
    for (size_t i=0; i < size_1; i++)
        test_data.push_back(*(((char*)&test_message) + i));
    test_inbox_1.set_message(test_data.begin(), test_data.end());
    ASSERT_EQ(1, test_inbox_1.num_available());
    EXPECT_EQ(0, test_inbox_1.get_newest(received_message));

    EXPECT_EQ(test_message.dynamic_feedback, received_message.dynamic_feedback);
    EXPECT_EQ(test_message.confidence_counter, received_message.confidence_counter);
    EXPECT_EQ(test_message.num_animals, received_message.num_animals);
    EXPECT_EQ(test_message.has_electricity, received_message.has_electricity);
    EXPECT_EQ(0, test_inbox_1.num_available());
}

TEST_F(BasicCommunicationTest, InboxReceiveMultipleMessages) {
    MessageInbox<test_struct_1> test_inbox_1(test_ID_1, *loopback_comm);
    test_struct_1 test_message = example_message();
    test_inbox_1.set(test_struct_1{});   // first, empty message
    test_inbox_1.set(test_message);
    ASSERT_EQ(2, test_inbox_1.num_available());

    EXPECT_EQ(1, test_inbox_1.get_newest(received_message));
    EXPECT_EQ(test_message.dynamic_feedback, received_message.dynamic_feedback);
    EXPECT_EQ(test_message.confidence_counter, received_message.confidence_counter);
    EXPECT_EQ(test_message.num_animals, received_message.num_animals);
    EXPECT_EQ(test_message.has_electricity, received_message.has_electricity);

    EXPECT_EQ(0, test_inbox_1.get_newest(received_message));
    EXPECT_EQ(0.0, received_message.dynamic_feedback);
    EXPECT_EQ(0, received_message.confidence_counter);
    EXPECT_EQ(0, received_message.num_animals);
    EXPECT_FALSE(received_message.has_electricity);
}

TEST_F(BasicCommunicationTest, InboxSkipMessage) {
    MessageInbox<test_struct_1, /*skip_every = */ 1> test_inbox_1(test_ID_1, *loopback_comm);
    test_struct_1 test_message = example_message();
    // should skip first message (default message)
    test_inbox_1.set(test_struct_1{});
    EXPECT_EQ(1, test_inbox_1.num_available());
    EXPECT_EQ(-1, test_inbox_1.get_newest(received_message));
    // should receive next message
    test_inbox_1.set(test_message);
    EXPECT_EQ(1, test_inbox_1.num_available());
    EXPECT_EQ(0, test_inbox_1.get_newest(received_message));
    EXPECT_EQ(test_message.dynamic_feedback, received_message.dynamic_feedback);
    EXPECT_EQ(test_message.num_animals, received_message.num_animals);
    EXPECT_EQ(test_message.has_electricity, received_message.has_electricity);
    // now queue is empty
    EXPECT_EQ(-1, test_inbox_1.get_newest(received_message));
    for (auto &_ : {0, 0}) { // do it twice
        // send test_message then empty message, check that only newer of the two is received
        test_inbox_1.set(test_message);
        test_inbox_1.set(test_struct_1{});
        EXPECT_EQ(2, test_inbox_1.num_available());
        EXPECT_EQ(0, test_inbox_1.get_newest(received_message));
        EXPECT_EQ(0.0, received_message.dynamic_feedback);
        EXPECT_EQ(0, received_message.num_animals);
        EXPECT_FALSE(received_message.has_electricity);
        EXPECT_EQ(0, test_inbox_1.num_available());
    }
}

TEST_F(BasicCommunicationTest, InboxClear) {
    MessageInbox<test_struct_1> test_inbox_1(test_ID_1, *loopback_comm);
    test_struct_1 test_message = example_message();
    test_inbox_1.set(test_struct_1{});
    test_inbox_1.set(test_message);
    ASSERT_EQ(2, test_inbox_1.num_available());
    test_inbox_1.clear();
    EXPECT_EQ(0, test_inbox_1.num_available());
}

TEST_F(BasicCommunicationTest, CreateOutbox) {
    MessageOutbox<test_struct_1> test_outbox_1(test_ID_1, *loopback_comm);
    EXPECT_EQ(0.0, test_outbox_1.message.dynamic_feedback);
    EXPECT_EQ(0, test_outbox_1.message.num_animals);
    EXPECT_FALSE(test_outbox_1.message.has_electricity);
    test_outbox_1.message.dynamic_feedback = 1000.23;
    EXPECT_EQ(0, loopback_comm->get_inboxes().size());
    EXPECT_EQ(sizeof(test_struct_1) + HEADER_SIZE, test_outbox_1.interface.msg_len);
    EXPECT_EQ(test_ID_1, test_outbox_1.interface.msgID);
}

TEST_F(BasicCommunicationTest, SendLoopback) {
    MessageInbox<test_struct_2> test_inbox_2(test_ID_2, *loopback_comm);   // should ignore this
    MessageInbox<test_struct_1> test_inbox_1(test_ID_1, *loopback_comm);
    MessageOutbox<test_struct_1> test_outbox_1(test_ID_1, *loopback_comm);
    EXPECT_EQ(2, loopback_comm->get_inboxes().size());
    test_outbox_1.message = example_message();

    ASSERT_EQ(0, test_outbox_1.send());
    loopback_comm->receive_messages();
    ASSERT_EQ(1, test_inbox_1.num_available());
    EXPECT_EQ(0, test_inbox_2.num_available());
    EXPECT_EQ(0, test_inbox_1.get_newest(received_message));

    EXPECT_EQ(test_outbox_1.message.dynamic_feedback, received_message.dynamic_feedback);
    EXPECT_EQ(test_outbox_1.message.num_animals, received_message.num_animals);
    EXPECT_EQ(test_outbox_1.message.has_electricity, received_message.has_electricity);
}

TEST_F(BasicCommunicationTest, SendLoopbackNonAlignedStruct) {
    MessageInbox<nonaligned_struct> test_inbox(test_ID_1, *loopback_comm);
    MessageOutbox<nonaligned_struct> test_outbox(test_ID_1, *loopback_comm);
    test_outbox.message = {.num_samples = 150, .water_level_m = 41.2, .should_polymerize=true};
    nonaligned_struct rx_nonaligned_message = {0, 0, false};

    ASSERT_EQ(0, test_outbox.send());
    loopback_comm->receive_messages();
    ASSERT_EQ(1, test_inbox.num_available());
    EXPECT_EQ(0, test_inbox.get_newest(rx_nonaligned_message));

    EXPECT_EQ(test_outbox.message.water_level_m, rx_nonaligned_message.water_level_m);
    EXPECT_EQ(test_outbox.message.num_samples, rx_nonaligned_message.num_samples);
    EXPECT_EQ(test_outbox.message.should_polymerize, rx_nonaligned_message.should_polymerize);
}

TEST_F(BasicCommunicationTest, LoopbackReceiveMultiple) {
    MessageInbox<test_struct_1> test_inbox_1(test_ID_1, *loopback_comm);
    MessageOutbox<test_struct_1> test_outbox_1(test_ID_1, *loopback_comm);
    // send empty message then example_message
    test_outbox_1.message = test_struct_1{};
    ASSERT_EQ(0, test_outbox_1.send());
    test_outbox_1.message = example_message();
    ASSERT_EQ(0, test_outbox_1.send());

    loopback_comm->receive_messages();
    ASSERT_EQ(2, test_inbox_1.num_available());

    EXPECT_EQ(1, test_inbox_1.get_newest(received_message));
    EXPECT_EQ(test_outbox_1.message.dynamic_feedback, received_message.dynamic_feedback);
    EXPECT_EQ(test_outbox_1.message.num_animals, received_message.num_animals);
    EXPECT_EQ(test_outbox_1.message.has_electricity, received_message.has_electricity);

    EXPECT_EQ(0, test_inbox_1.get_newest(received_message));
    EXPECT_EQ(0.0, received_message.dynamic_feedback);
    EXPECT_EQ(0, received_message.num_animals);
    EXPECT_FALSE(received_message.has_electricity);
}

TEST_F(BasicCommunicationTest, ForwardMessage) {
    std::unique_ptr<LoopbackCommunicator> other_comm;
    other_comm = std::make_unique<LoopbackCommunicator>("other_comm");

    // outbox, message to send, inboxes to receive
    MessageOutbox<test_struct_1> test_outbox(test_ID_1, *loopback_comm);
    test_outbox.message = example_message();
    // loopback_comm forwards message id 1 to other_comm
    MessageInbox<test_struct_1> test_inbox(test_ID_1, *loopback_comm, other_comm.get());
    MessageInbox<test_struct_1> other_inbox(test_ID_1, *other_comm);

    // send message 1
    ASSERT_EQ(0, test_outbox.send());
    loopback_comm->receive_messages();

    // check it's received by loopback
    ASSERT_EQ(1, test_inbox.num_available());
    EXPECT_EQ(0, test_inbox.get_newest(received_message));
    EXPECT_EQ(test_outbox.message.dynamic_feedback, received_message.dynamic_feedback);
    EXPECT_EQ(test_outbox.message.num_animals, received_message.num_animals);
    EXPECT_EQ(test_outbox.message.has_electricity, received_message.has_electricity);

    // check it's received by other_comm
    received_message = {0, 0, 0, false};
    other_comm->receive_messages();
    ASSERT_EQ(1, other_inbox.num_available());
    EXPECT_EQ(0, other_inbox.get_newest(received_message));
    EXPECT_EQ(test_outbox.message.dynamic_feedback, received_message.dynamic_feedback);
    EXPECT_EQ(test_outbox.message.num_animals, received_message.num_animals);
    EXPECT_EQ(test_outbox.message.has_electricity, received_message.has_electricity);
}

TEST_F(BasicCommunicationTest, DontForwardMessage) {
    std::unique_ptr<LoopbackCommunicator> other_comm;
    other_comm = std::make_unique<LoopbackCommunicator>("other_comm");

    // outbox, message to send, inboxes to receive
    MessageOutbox<test_struct_1> test_outbox(test_ID_1, *loopback_comm);
    test_outbox.message = example_message();
    MessageInbox<test_struct_1> test_inbox(test_ID_1, *loopback_comm);
    MessageInbox<test_struct_1> other_inbox(test_ID_1, *other_comm);
    // loopback_comm forwards message id 2, NOT ID 1
    MessageInbox<test_struct_1> test_inbox_2(test_ID_2, *loopback_comm, other_comm.get());

    // send message 1
    ASSERT_EQ(0, test_outbox.send());
    loopback_comm->receive_messages();

    // check it's received by loopback
    ASSERT_EQ(1, test_inbox.num_available());
    EXPECT_EQ(0, test_inbox.get_newest(received_message));

    // check it's NOT received by other_comm
    other_comm->receive_messages();
    ASSERT_EQ(0, other_inbox.num_available());
    EXPECT_EQ(-1, other_inbox.get_newest(received_message));
}

TEST_F(BasicCommunicationTest, CantForwardToSelf) {
    EXPECT_THROW({
        MessageInbox<test_struct_1> test_inbox(test_ID_1, *loopback_comm, loopback_comm.get());
    }, std::invalid_argument);
}
