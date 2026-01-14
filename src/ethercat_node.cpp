#include "leg_robot/main.h"
#include "rclcpp/rclcpp.hpp"
#include <chrono>
#include <memory>
#include <thread>

#define SlaveNum 1
#define AnaInSlavePos 0, 0
#define Beckhoff_AX58100  0x00000009, 0x26483052

using namespace std::chrono_literals;


union RV_TypeConvert
{
    float to_float;
    int to_int;
    unsigned int to_uint;
    uint8_t buf[4];
} rv_type_convert;

ec_pdo_entry_info_t slave_0_pdo_entries_out[68];

ec_pdo_entry_info_t slave_0_pdo_entries_in[68];

ec_pdo_entry_info_t slave_0_pdo_entries_out_pdo[] = {
    {0x6020, 0x01,  1},
    {0x6020, 0x02,  1},
    {0x6020, 0x03,  2},
    {0x6020, 0x05,  2},
    {0x0000, 0x00,  8},
    {0x1802, 0x07,  1},
    {0x1802, 0x09,  1},
    {0x6020, 0x0b, 16},
    {0x6020, 0x0c, 16},
};

ec_pdo_info_t slave_0_pdos[] = {
    {0x1601, 68, slave_0_pdo_entries_out},
    {0x1a00, 68, slave_0_pdo_entries_in},
    {0x1a02, 9, slave_0_pdo_entries_out_pdo},
};
ec_sync_info_t slave_0_syncs[] = {
    {0, EC_DIR_OUTPUT, 0, nullptr, EC_WD_DISABLE},
    {1, EC_DIR_INPUT , 0, nullptr, EC_WD_DISABLE},
    {2, EC_DIR_OUTPUT, 1, slave_0_pdos, EC_WD_ENABLE},
    {3, EC_DIR_INPUT , 2, slave_0_pdos + 1, EC_WD_DISABLE},
    {0xff}
};

EtherCAT_Msg tx_msg[SlaveNum];
EtherCAT_Msg rx_msg[SlaveNum];

OD_Motor_Msg rv_motor_msg[SlaveNum][6];

PDO_Struct pdo_struct[SlaveNum];
ec_pdo_entry_reg_t domain_regs_in[68 * 2 * SlaveNum + 1];


// 手动初始化PDO配置数组
void init_pdo_entries(ec_pdo_entry_info_t* pdo_entries_out, ec_pdo_entry_info_t* pdo_entries_in)
{
    for (int i = 0; i < 68; i++)
    {
        int subindex = (i + 1);
        int bit_length = (i - 2) % 11 ? 8 : 32;

        pdo_entries_out[i] = (ec_pdo_entry_info_t){0x7010, static_cast<uint8_t>(subindex), static_cast<uint8_t>(bit_length)};
        pdo_entries_in[i] = (ec_pdo_entry_info_t){0x6000, static_cast<uint8_t>(subindex), static_cast<uint8_t>(bit_length)};
    }
}


// 手动初始化PDO映射
void init_domain_regs(ec_pdo_entry_reg_t* domain_regs)
{
    int i = 0;

    for (uint16_t slave = 0; slave < SlaveNum; slave++)
    {
        domain_regs[i++] = (ec_pdo_entry_reg_t){
            0, slave, Beckhoff_AX58100, 0x7010, 1, &pdo_struct[slave].OUT_NOTOR_NUM
        };
        domain_regs[i++] = (ec_pdo_entry_reg_t){
            0, slave, Beckhoff_AX58100, 0x7010, 2, &pdo_struct[slave].OUT_CAN_IDE
        };

        // 为每个电机初始化输出PDO映射
        for (int motor = 0; motor < 6; motor++)
        {
            domain_regs[i++] = (ec_pdo_entry_reg_t){
                0, slave, Beckhoff_AX58100, 0x7010, static_cast<uint8_t>(3 + motor * 11), &pdo_struct[slave].OUT_MOTOR[motor].ID
            };
            domain_regs[i++] = (ec_pdo_entry_reg_t){
                0, slave, Beckhoff_AX58100, 0x7010, static_cast<uint8_t>(4 + motor * 11), &pdo_struct[slave].OUT_MOTOR[motor].RTR
            };
            domain_regs[i++] = (ec_pdo_entry_reg_t){
                0, slave, Beckhoff_AX58100, 0x7010, static_cast<uint8_t>(5 + motor * 11), &pdo_struct[slave].OUT_MOTOR[motor].DLC
            };
            for (int data_idx = 0; data_idx < 8; data_idx++)
            {
                domain_regs[i++] = (ec_pdo_entry_reg_t){
                    0, slave, Beckhoff_AX58100, 0x7010, static_cast<uint8_t>(6 + data_idx + motor * 11),
                    &pdo_struct[slave].OUT_MOTOR[motor].DATA[data_idx]
                };
            }
        }
    }
    for (uint16_t slave = 0; slave < SlaveNum; slave++)
    {
        domain_regs[i++] = (ec_pdo_entry_reg_t){0, slave, Beckhoff_AX58100, 0x6000, 1, &pdo_struct[slave].IN_MOTOR_NUM};
        domain_regs[i++] = (ec_pdo_entry_reg_t){0, slave, Beckhoff_AX58100, 0x6000, 2, &pdo_struct[slave].IN_MOTOR_IDE};

        // 为每个电机初始化输入PDO映射
        for (int motor = 0; motor < 6; motor++)
        {
            domain_regs[i++] = (ec_pdo_entry_reg_t){
                0, slave, Beckhoff_AX58100, 0x6000, static_cast<uint8_t>(3 + motor * 11), &pdo_struct[slave].IN_MOTOR[motor].ID
            };
            domain_regs[i++] = (ec_pdo_entry_reg_t){
                0, slave, Beckhoff_AX58100, 0x6000, static_cast<uint8_t>(4 + motor * 11), &pdo_struct[slave].IN_MOTOR[motor].RTR
            };
            domain_regs[i++] = (ec_pdo_entry_reg_t){
                0, slave, Beckhoff_AX58100, 0x6000, static_cast<uint8_t>(5 + motor * 11), &pdo_struct[slave].IN_MOTOR[motor].DLC
            };
            for (int data_idx = 0; data_idx < 8; data_idx++)
            {
                domain_regs[i++] = (ec_pdo_entry_reg_t){
                    0, slave, Beckhoff_AX58100, 0x6000, static_cast<uint8_t>(6 + data_idx + motor * 11),
                    &pdo_struct[slave].IN_MOTOR[motor].DATA[data_idx]
                };
            }
        }
    }

    // 结束标记
    domain_regs[i] = (ec_pdo_entry_reg_t){0xff};
}

/*****************************************************************************/
void check_domain_state(rclcpp::Logger logger)
{
    ec_domain_state_t ds;

    ecrt_domain_state(domain, &ds);

    if (!(ds.working_counter && ds.wc_state))
        return;

    if (ds.working_counter != domain_state.working_counter)
    {
        RCLCPP_INFO(logger, "Domain1: WC %u.", ds.working_counter);
    }
    if (ds.wc_state != domain_state.wc_state)
    {
        RCLCPP_INFO(logger, "Domain1: State %u.", ds.wc_state);
    }

    domain_state = ds;
}

void check_master_state(rclcpp::Logger logger)
{
    ec_master_state_t ms;

    ecrt_master_state(master, &ms);

    if (ms.slaves_responding != master_state.slaves_responding)
    {
        RCLCPP_INFO(logger, "%u slave(s).", ms.slaves_responding);
    }
    if (ms.al_states != master_state.al_states)
    {
        RCLCPP_INFO(logger, "AL states: 0x%02X.", ms.al_states);
    }
    if (ms.link_up != master_state.link_up)
    {
        RCLCPP_INFO(logger, "Link is %s.", ms.link_up ? "up" : "down");
    }

    master_state = ms;
}

/****************************************************************************/
static void inc_period(period_info* pinfo)
{
    pinfo->next_period.tv_nsec += pinfo->period_ns;
    while (pinfo->next_period.tv_nsec >= 1000000000)
    {
        /* timespec nsec overflow */
        pinfo->next_period.tv_sec++;
        pinfo->next_period.tv_nsec -= 1000000000;
    }
}

/****************************************************************************/
static void periodic_task_init(period_info* pinfo)
{
    /* for simplicity, hardcoding a 1 ms period */
    pinfo->period_ns = 1000000;
    /* find timestamp to first run */
    clock_gettime(1, &(pinfo->next_period));
}

static void wait_rest_of_period(period_info* pinfo)
{
    inc_period(pinfo);
    /* for simplicity, ignoring possibilities of signal wakes */
    clock_nanosleep(1, 1, &pinfo->next_period, nullptr);
}

static void ethercat_data_exchange()
{
    for (int slave = 0; slave < SlaveNum; slave++) {
        rx_msg[slave].can_ide = EC_READ_U8(domain_pd+pdo_struct[slave].IN_MOTOR_IDE);
        rx_msg[slave].motor_num = EC_READ_U8(domain_pd+pdo_struct[slave].IN_MOTOR_NUM);

        EC_WRITE_U8(domain_pd+pdo_struct[slave].OUT_CAN_IDE, tx_msg[slave].can_ide);
        EC_WRITE_U8(domain_pd+pdo_struct[slave].OUT_NOTOR_NUM, tx_msg[slave].motor_num );

        for(int i = 0; i < 6; i++) {
            rx_msg[slave].motor[i].id = EC_READ_U32(domain_pd+pdo_struct[slave].IN_MOTOR[i].ID);
            rx_msg[slave].motor[i].rtr = EC_READ_U8(domain_pd+pdo_struct[slave].IN_MOTOR[i].RTR);
            rx_msg[slave].motor[i].dlc = EC_READ_U8(domain_pd+pdo_struct[slave].IN_MOTOR[i].DLC);

            EC_WRITE_U32(domain_pd+pdo_struct[slave].OUT_MOTOR[i].ID, tx_msg[slave].motor[i].id);
            EC_WRITE_U8(domain_pd+pdo_struct[slave].OUT_MOTOR[i].RTR, tx_msg[slave].motor[i].rtr);
            EC_WRITE_U8(domain_pd+pdo_struct[slave].OUT_MOTOR[i].DLC, tx_msg[slave].motor[i].dlc);

            for(int j = 0; j < 8; j++) {
                rx_msg[slave].motor[i].data[j] = EC_READ_U8(domain_pd+pdo_struct[slave].IN_MOTOR[i].DATA[j]);
                
                EC_WRITE_U8(domain_pd+pdo_struct[slave].OUT_MOTOR[i].DATA[j], tx_msg[slave].motor[i].data[j]);
            }
        }
    }
}

static void do_ec_task(rclcpp::Logger logger)
{
    ethercat_data_exchange();

    ecrt_master_receive(master);
    ecrt_domain_process(domain);

    check_domain_state(logger);
    check_master_state(logger);

    // set_motor_speed(&tx_msg[0], 1, 3, 10, 40, 2);
    // set_motor_speed(&tx_msg[1], 1, 4, 20, 40, 2);

    MotorIDReading(tx_msg);

    RV_can_data_repack_all(rx_msg, comm_ack, rv_motor_msg, SlaveNum, 1);

    ecrt_domain_queue(domain);
    ecrt_master_send(master);
}

class EtherCatNode : public rclcpp::Node
{
public:
    EtherCatNode() : Node("ethercat_node")
    {
        // 初始化EtherCAT
        if (init_ethercat() != 0) {
            RCLCPP_ERROR(this->get_logger(), "Failed to initialize EtherCAT");
            throw std::runtime_error("EtherCAT initialization failed");
        }
        
        RCLCPP_INFO(this->get_logger(), "EtherCAT initialized successfully");
        
        // 创建定时器执行周期性任务
        timer_ = this->create_wall_timer(
            1ms,  // 1ms周期
            std::bind(&EtherCatNode::timer_callback, this));
            
        RCLCPP_INFO(this->get_logger(), "EtherCAT node started");
    }
    
    ~EtherCatNode()
    {
        RCLCPP_INFO(this->get_logger(), "EtherCAT node shutting down");
    }

private:
    void timer_callback()
    {
        do_ec_task(this->get_logger());
    }
    
    rclcpp::TimerBase::SharedPtr timer_;
};

int init_ethercat()
{
    init_pdo_entries(slave_0_pdo_entries_out, slave_0_pdo_entries_in);
    init_domain_regs(domain_regs_in);

    ec_slave_config_t* sc[SlaveNum];
    master = ecrt_request_master(0);
    if (!master)
    {
        return -1;
    }
    domain = ecrt_master_create_domain(master);
    if (!domain)
    {
        return -1;
    }
    for (int slave = 0; slave < SlaveNum; slave++)
    {
        if (!((sc[slave] = ecrt_master_slave_config(master, 0, slave, Beckhoff_AX58100))))
        {
            fprintf(stderr, "Failed to get slave %d configuration.\n", slave);
            return -1;
        }
        // printf("Configuring PDOs for slave %d...\n", slave);
        if (ecrt_slave_config_pdos(sc[slave], EC_END, slave_0_syncs))
        {
            fprintf(stderr, "Failed to configure PDOs for slave %d.\n", slave);
            return -1;
        }
    }

    if (ecrt_domain_reg_pdo_entry_list(domain, domain_regs_in))
    {
        fprintf(stderr, "PDO entry registration failed!\n");
        return -1;
    }
    // printf("Activating master...\n");
    if (ecrt_master_activate(master))
    {
        return -1;
    }
    if (!((domain_pd = ecrt_domain_data(domain))))
    {
        return -1;
    }
    
    return 0;
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    
    try {
        auto node = std::make_shared<EtherCatNode>();
        rclcpp::spin(node);
    } catch (const std::exception& e) {
        RCLCPP_ERROR(rclcpp::get_logger("ethercat_main"), "Exception: %s", e.what());
        return -1;
    }
    
    rclcpp::shutdown();
    return 0;
}
