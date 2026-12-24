#include <Arduino.h>
#include <esp_log.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <geometry_msgs/msg/twist.h>
#include <sensor_msgs/msg/imu.h>
#include <sensor_msgs/msg/joint_state.h>
#include <diagnostic_msgs/msg/diagnostic_array.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include "config/settings.h"
#include "drivers/imu_driver.h"
#include "microros/control.h"
#include "microros/encoder.h"
#include "microros/wheel_pid.h"
#include "microros/telemetry.h"

namespace {
static_assert(MicroRosConfig::COMMAND_MS+Config::MOTOR_CONTROL_PERIOD_MS < 500, "Local deadman margin");

// Glitch-free motor channel for closed-loop PID: never drops LEDC PWM to 0 on
// same-direction duty updates (unlike open-loop MotorDriver::writeOutput).
class SmoothMotorChannel {
 public:
  explicit constexpr SmoothMotorChannel(Core::MotorConfig config) : config_(config) {}
  bool begin() {
    commanded_ = applied_ = 0;
    reversing_ = false;
    pinMode(config_.pins.pwm, OUTPUT);
    digitalWrite(config_.pins.pwm, LOW);
    pinMode(config_.pins.in1, OUTPUT);
    pinMode(config_.pins.in2, OUTPUT);
    digitalWrite(config_.pins.in1, LOW);
    digitalWrite(config_.pins.in2, LOW);
    if (!ledcAttachChannel(config_.pins.pwm, Config::PWM_HZ,
                           Config::PWM_BITS, config_.pwmChannel)) {
      digitalWrite(config_.pins.pwm, LOW);
      return false;
    }
    initialized_ = true;
    stop();
    return true;
  }
  void stop() {
    commanded_ = 0;
    reversing_ = false;
    if (!initialized_) return;
    ledcWrite(config_.pins.pwm, 0);
    digitalWrite(config_.pins.in1, LOW);
    digitalWrite(config_.pins.in2, LOW);
    applied_ = 0;
  }
  void setSpeed(int16_t speed) {
    if (!initialized_) return;
    commanded_ = std::clamp<int16_t>(speed, -Config::MAX_PWM, Config::MAX_PWM);
    if (commanded_ == 0) {
      if (applied_ != 0 || reversing_) stop();
      return;
    }
    const int16_t target = config_.invertDirection ? -commanded_ : commanded_;
    if (int32_t(applied_) * target < 0) {
      ledcWrite(config_.pins.pwm, 0);
      digitalWrite(config_.pins.in1, LOW);
      digitalWrite(config_.pins.in2, LOW);
      applied_ = 0;
      stoppedAt_ = millis();
      reversing_ = true;
      return;
    }
    if (reversing_ && uint32_t(millis() - stoppedAt_) < Config::MOTOR_REVERSE_DEADTIME_MS) return;
    reversing_ = false;
    if (target == applied_) return;
    if (applied_ == 0) {
      digitalWrite(config_.pins.in1, target > 0 ? HIGH : LOW);
      digitalWrite(config_.pins.in2, target < 0 ? HIGH : LOW);
    }
    ledcWrite(config_.pins.pwm, target < 0 ? -target : target);
    applied_ = target;
  }
  int16_t getAppliedSpeed() const { return applied_; }
 private:
  const Core::MotorConfig config_;
  bool initialized_ = false, reversing_ = false;
  int16_t commanded_ = 0, applied_ = 0;
  uint32_t stoppedAt_ = 0;
};

SmoothMotorChannel motors[4] = {
  SmoothMotorChannel{Config::MOTOR_CONFIGS[0]}, SmoothMotorChannel{Config::MOTOR_CONFIGS[1]},
  SmoothMotorChannel{Config::MOTOR_CONFIGS[2]}, SmoothMotorChannel{Config::MOTOR_CONFIGS[3]}};
Drivers::ImuDriver imu;
MicroRos::EncoderBank encoders;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
MicroRos::Control control;
MicroRos::WheelPidBank wheelPid;
Communication::ImuReading reading;
Core::WheelSpeeds applied{};
const char *stopReason = "BOOT_STOP";
bool motorReady=false, imuTaskReady=false;
std::array<double,3> gyroBiasDeg{};
bool gyroBiasReady=false;
uint8_t gyroCalibCount=0;
constexpr uint32_t GYRO_CALIB_SAMPLES=1500/Config::IMU_SAMPLE_MS; // 1.5 s standing still
constexpr double GYRO_BIAS_ALPHA=Config::IMU_SAMPLE_MS/10000.0;    // 10 s time constant
static_assert(GYRO_CALIB_SAMPLES>0 && GYRO_CALIB_SAMPLES<=UINT8_MAX);
std::array<double,3> gyroCalibSum{};

// One transport owner (ROS task); no other task prints to either serial object.
Stream &serialStream() { return MicroRosConfig::USE_UART0 ? static_cast<Stream &>(Serial0) : static_cast<Stream &>(Serial); }
void disconnected(const char *why) {
  portENTER_CRITICAL(&mux);
  control.disconnect(why);
  portEXIT_CRITICAL(&mux);
}
void motorTask(void *) {
  TickType_t wake=xTaskGetTickCount();
  for (;;) {
    const uint32_t now=millis();
    const bool usePid=MicroRos::pidConfigured(MicroRosConfig::PID) &&
                      encoders.initialized() &&
                      MicroRos::encoderCalibrated(MicroRosConfig::ENCODER);
    std::array<double,Core::WHEEL_COUNT> targets{};
    Core::WheelSpeeds duty{};
    bool pidActive=false;
    const char *reason=nullptr;

    portENTER_CRITICAL(&mux);
    if (usePid) {
      pidActive=control.tickTargets(now,Config::MOTOR_OUTPUT_ENABLED,MicroRosConfig::CALIBRATION,targets);
    } else {
      duty=control.tick(now,Config::MOTOR_OUTPUT_ENABLED,MicroRosConfig::CALIBRATION);
    }
    reason=control.reason();
    portEXIT_CRITICAL(&mux);

    if (usePid) {
      if (pidActive) {
        std::array<int64_t,Core::WHEEL_COUNT> ticks{};
        std::array<uint64_t,Core::WHEEL_COUNT> invalid{};
        encoders.readTicks(MicroRosConfig::ENCODER,ticks,invalid);
        duty=wheelPid.update(targets,true,ticks,now,MicroRosConfig::ENCODER,
                             MicroRosConfig::PID,MicroRosConfig::CALIBRATION.maxPwm);
      } else {
        wheelPid.reset();
        duty={};
      }
    } else {
      wheelPid.reset();
    }

    Core::WheelSpeeds actual{};
    for (size_t i=0;i<4;++i) { motors[i].setSpeed(duty[i]); actual[i]=motors[i].getAppliedSpeed(); }
    portENTER_CRITICAL(&mux);
    applied=actual; stopReason=reason;
    portEXIT_CRITICAL(&mux);
    vTaskDelayUntil(&wake,pdMS_TO_TICKS(Config::MOTOR_CONTROL_PERIOD_MS));
  }
}
void imuTask(void *) {
  imu.begin();
  uint32_t lastCalibSeq=0;
  TickType_t wake=xTaskGetTickCount();
  for (;;) {
    imu.update();
    const auto sample=imu.snapshot();
    portENTER_CRITICAL(&mux);
    reading=sample;
    const bool motorsStopped=(applied[0]==0 && applied[1]==0 && applied[2]==0 && applied[3]==0);
    if (!gyroBiasReady && sample.initialized && sample.valid && sample.hasSample &&
        sample.sampleSeq!=lastCalibSeq) {
      lastCalibSeq=sample.sampleSeq;
      const bool calm=motorsStopped && std::abs(sample.axes[3])<12.0 &&
                      std::abs(sample.axes[4])<12.0 && std::abs(sample.axes[5])<12.0;
      if (calm) {
        if (gyroCalibCount==0) {
          for (size_t i=0;i<3;++i) gyroCalibSum[i]=sample.axes[3+i];
        } else {
          for (size_t i=0;i<3;++i) gyroCalibSum[i]+=sample.axes[3+i];
        }
        if (++gyroCalibCount>=GYRO_CALIB_SAMPLES) {
          for (size_t i=0;i<3;++i) gyroBiasDeg[i]=gyroCalibSum[i]/static_cast<double>(gyroCalibCount);
          gyroBiasReady=true;
        }
      } else {
        gyroCalibCount=0;
      }
    }
    portEXIT_CRITICAL(&mux);
    // Fixed rate. After a slow probe or recovery, resume instead of catching up in a burst.
    if (!xTaskDelayUntil(&wake,pdMS_TO_TICKS(Config::IMU_SAMPLE_MS))) {
      vTaskDelay(1);
      wake=xTaskGetTickCount();
    }
  }
}
void commandCallback(const void *data) {
  const auto &cmd=*static_cast<const geometry_msgs__msg__Twist *>(data);
  const bool supported=std::isfinite(cmd.linear.z) && std::isfinite(cmd.angular.x) &&
                       std::isfinite(cmd.angular.y) && cmd.linear.z==0 && cmd.angular.x==0 && cmd.angular.y==0;
  portENTER_CRITICAL(&mux);
  if (supported) control.command(cmd.linear.x,cmd.linear.y,cmd.angular.z,millis(),MicroRosConfig::CALIBRATION);
  else control.reject("UNSUPPORTED_OR_INVALID_AXES");
  portEXIT_CRITICAL(&mux);
}

rcl_allocator_t allocator;
rcl_init_options_t options;
rclc_support_t support{};
rcl_node_t node;
rcl_publisher_t imuPub, jointPub, diagPub;
rcl_subscription_t sub;
rclc_executor_t executor;
bool optionsOk=false,supportOk=false,nodeOk=false,imuPubOk=false,jointPubOk=false;
bool diagPubOk=false,subOk=false,executorOk=false;
geometry_msgs__msg__Twist cmdMessage{};
sensor_msgs__msg__Imu imuMessage{};
sensor_msgs__msg__JointState jointMessage{};
diagnostic_msgs__msg__DiagnosticArray diagMessage{};
diagnostic_msgs__msg__DiagnosticStatus diagStatus{};
constexpr size_t KV_COUNT=21;
diagnostic_msgs__msg__KeyValue kv[KV_COUNT]{};
char kvKeys[KV_COUNT][32]{},kvValues[KV_COUNT][96]{};
char imuFrame[]="imu_link",jointFrame[]="",diagFrame[]="",diagName[]="dynamuhsim_base",hardwareId[]="esp32-s3";
rosidl_runtime_c__String jointNameStrings[Core::WHEEL_COUNT]{};
char jointNameBuf[Core::WHEEL_COUNT][32]{};
double jointPos[Core::WHEEL_COUNT]{},jointVel[Core::WHEEL_COUNT]{};
char diagText[96]{};
MicroRos::ClockSync agentClock;
MicroRos::PublishHealth imuHealth{15}; // 150 ms at 100 Hz, like three joint frames.
MicroRos::PublishHealth jointHealth, diagHealth;
uint32_t pingErrors=0, sessions=0;
uint32_t publishedSeq=0;
bool havePublished=false;

void bind(rosidl_runtime_c__String &value,char *data,size_t capacity) {
  value.data=data;value.capacity=capacity;value.size=std::strlen(data);
}
void prepareMessages() {
  bind(imuMessage.header.frame_id,imuFrame,sizeof(imuFrame));
  bind(jointMessage.header.frame_id,jointFrame,sizeof(jointFrame));
  for (size_t i=0;i<Core::WHEEL_COUNT;++i) {
    std::snprintf(jointNameBuf[i],sizeof(jointNameBuf[i]),"%s",MicroRosConfig::JOINT_NAMES[i]);
    bind(jointNameStrings[i],jointNameBuf[i],sizeof(jointNameBuf[i]));
  }
  jointMessage.name.data=jointNameStrings;
  jointMessage.name.size=jointMessage.name.capacity=Core::WHEEL_COUNT;
  jointMessage.position.data=jointPos;
  jointMessage.position.size=jointMessage.position.capacity=Core::WHEEL_COUNT;
  jointMessage.velocity.data=jointVel;
  jointMessage.velocity.size=jointMessage.velocity.capacity=Core::WHEEL_COUNT;
  bind(diagMessage.header.frame_id,diagFrame,sizeof(diagFrame));
  imuMessage.orientation_covariance[0]=-1; // No orientation estimate, no fabricated quaternion.
  imuMessage.angular_velocity_covariance[0]=0.001;
  imuMessage.angular_velocity_covariance[4]=0.001;
  imuMessage.angular_velocity_covariance[8]=0.0008;
  imuMessage.linear_acceleration_covariance[0]=0.02;
  imuMessage.linear_acceleration_covariance[4]=0.02;
  imuMessage.linear_acceleration_covariance[8]=0.02;
  bind(diagStatus.name,diagName,sizeof(diagName));
  bind(diagStatus.hardware_id,hardwareId,sizeof(hardwareId));
  bind(diagStatus.message,diagText,sizeof(diagText));
  diagMessage.status.data=&diagStatus;diagMessage.status.size=diagMessage.status.capacity=1;
  diagStatus.values.data=kv;diagStatus.values.size=diagStatus.values.capacity=KV_COUNT;
  const char *keys[KV_COUNT]={"agent_connected","motor_enabled","stop_reason","calibration",
    "time_sync","imu_initialized","imu_status","imu_sample_seq","imu_age_ms","encoder_available",
    "applied_pwm_FL","applied_pwm_FR","applied_pwm_RL","applied_pwm_RR","transport",
    "imu_startup","imu_first_sample_ms","imu_i2c_detail","publish_errors","link_stats","imu_i2c_errors"};
  for (size_t i=0;i<KV_COUNT;++i) {
    std::snprintf(kvKeys[i],sizeof(kvKeys[i]),"%s",keys[i]);
    bind(kv[i].key,kvKeys[i],sizeof(kvKeys[i]));
    bind(kv[i].value,kvValues[i],sizeof(kvValues[i]));
  }
}
template<class... Args> void value(size_t index,const char *format,Args... args) {
  std::snprintf(kvValues[index],sizeof(kvValues[index]),format,args...);
  kv[index].value.size=std::strlen(kvValues[index]);
}
void zeroEntities() {
  options=rcl_get_zero_initialized_init_options();support={};
  node=rcl_get_zero_initialized_node();sub=rcl_get_zero_initialized_subscription();
  imuPub=rcl_get_zero_initialized_publisher();jointPub=rcl_get_zero_initialized_publisher();
  diagPub=rcl_get_zero_initialized_publisher();executor=rclc_executor_get_zero_initialized_executor();
}
// Track all fini errors; this task never owns motor pins or holds mux while waiting.
bool cleanup() {
  bool ok=true;
  if (supportOk) {
    auto *context=rcl_context_get_rmw_context(&support.context);
    ok=(rmw_uros_set_context_entity_destroy_session_timeout(context,0)==RMW_RET_OK) && ok;
  }
  if (executorOk) { ok=(rclc_executor_fini(&executor)==RCL_RET_OK)&&ok;executorOk=false; }
  if (subOk) { ok=(rcl_subscription_fini(&sub,&node)==RCL_RET_OK)&&ok;subOk=false; }
  if (diagPubOk) { ok=(rcl_publisher_fini(&diagPub,&node)==RCL_RET_OK)&&ok;diagPubOk=false; }
  if (jointPubOk) { ok=(rcl_publisher_fini(&jointPub,&node)==RCL_RET_OK)&&ok;jointPubOk=false; }
  if (imuPubOk) { ok=(rcl_publisher_fini(&imuPub,&node)==RCL_RET_OK)&&ok;imuPubOk=false; }
  if (nodeOk) { ok=(rcl_node_fini(&node)==RCL_RET_OK)&&ok;nodeOk=false; }
  if (supportOk) { ok=(rclc_support_fini(&support)==RCL_RET_OK)&&ok;supportOk=false; }
  if (optionsOk) { ok=(rcl_init_options_fini(&options)==RCL_RET_OK)&&ok;optionsOk=false; }
  rcl_reset_error();zeroEntities();return ok;
}
int64_t localNanos() { return esp_timer_get_time()*1000; }
// False asks for an early retry. Stamping continues while agentClock is usable.
bool syncClock(int timeoutMs) {
  const bool replied=rmw_uros_sync_session(timeoutMs)==RMW_RET_OK;
  return agentClock.record(replied,rmw_uros_epoch_nanos(),localNanos());
}
bool createEntities() {
  zeroEntities();allocator=rcl_get_default_allocator();
  if (rcl_init_options_init(&options,allocator)!=RCL_RET_OK) return false;
  optionsOk=true;
  // A new XRCE client key on every connection prevents reusing an old session.
  if (rmw_uros_options_set_client_key(esp_random()|1U,rcl_init_options_get_rmw_init_options(&options))!=RMW_RET_OK) return false;
  if (rclc_support_init_with_options(&support,0,nullptr,&options,&allocator)!=RCL_RET_OK) return false;
  supportOk=true;
  if (rmw_uros_set_context_entity_creation_session_timeout(rcl_context_get_rmw_context(&support.context),200)!=RMW_RET_OK) return false;
  if (rclc_node_init_default(&node,"dynamuhsim_base","/dynamuhsim",&support)!=RCL_RET_OK) return false;
  nodeOk=true;
  rmw_qos_profile_t qos=rmw_qos_profile_sensor_data;
  qos.history=RMW_QOS_POLICY_HISTORY_KEEP_LAST;qos.depth=1;
  qos.durability=RMW_QOS_POLICY_DURABILITY_VOLATILE;
  if (rclc_subscription_init(&sub,&node,ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs,msg,Twist),"cmd_vel",&qos)!=RCL_RET_OK) return false;
  subOk=true;
  if (rclc_publisher_init_best_effort(&imuPub,&node,ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs,msg,Imu),"imu/data_raw")!=RCL_RET_OK) return false;
  imuPubOk=true;
  if (rclc_publisher_init_best_effort(&jointPub,&node,ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs,msg,JointState),"joint_states")!=RCL_RET_OK) return false;
  jointPubOk=true;
  if (rclc_publisher_init_best_effort(&diagPub,&node,ROSIDL_GET_MSG_TYPE_SUPPORT(diagnostic_msgs,msg,DiagnosticArray),"diagnostics")!=RCL_RET_OK) return false;
  diagPubOk=true;
  if (rclc_executor_init(&executor,&support.context,1,&allocator)!=RCL_RET_OK) return false;
  executorOk=true;
  if (rclc_executor_add_subscription(&executor,&sub,&cmdMessage,commandCallback,ON_NEW_DATA)!=RCL_RET_OK) return false;
  if (rclc_executor_prepare(&executor)!=RCL_RET_OK) return false;
  // Do not republish the last pre-reconnect physical sample as a new one.
  portENTER_CRITICAL(&mux);publishedSeq=reading.sampleSeq;portEXIT_CRITICAL(&mux);
  havePublished=true;cmdMessage={};
  agentClock.reset();syncClock(100);
  encoders.resetVelocityBaseline(millis());
  imuHealth.consecutive=jointHealth.consecutive=diagHealth.consecutive=0;
  ++sessions;
  return true;
}
bool stamp(builtin_interfaces__msg__Time &stamp,uint32_t ageMs) {
  const int64_t local=localNanos();
  if (!agentClock.usable(local)) return false;
  const int64_t epoch=agentClock.epoch(local)-int64_t(ageMs)*1000000;
  if (epoch<=0 || epoch/1000000000>INT32_MAX) return false;
  stamp.sec=static_cast<int32_t>(epoch/1000000000);
  stamp.nanosec=static_cast<uint32_t>(epoch%1000000000);return true;
}
// A dropped best-effort message is not by itself a lost session.
bool publish(rcl_publisher_t &publisher, const void *message, MicroRos::PublishHealth &health) {
  const bool success=rcl_publish(&publisher,message,nullptr)==RCL_RET_OK;
  if (!success) rcl_reset_error();
  return health.record(success);
}
bool publishImu() {
  portENTER_CRITICAL(&mux);
  const auto sample=reading;
  const auto pwm=applied;
  auto bias=gyroBiasDeg;
  const bool biasReady=gyroBiasReady;
  const uint32_t age=millis()-sample.lastUpdate;
  if (!sample.initialized || !sample.valid || !sample.hasSample || age>=Config::IMU_STALE_MS ||
      (havePublished && sample.sampleSeq==publishedSeq)) {
    portEXIT_CRITICAL(&mux);
    return true;
  }
  for (size_t i=0;i<6;++i) if (!std::isfinite(sample.axes[i])) { portEXIT_CRITICAL(&mux); return true; }

  const bool motorsStopped=(pwm[0]==0 && pwm[1]==0 && pwm[2]==0 && pwm[3]==0);
  if (biasReady && motorsStopped && std::abs(sample.axes[3]-bias[0])<8.0 &&
      std::abs(sample.axes[4]-bias[1])<8.0 && std::abs(sample.axes[5]-bias[2])<8.0) {
    // Gently track thermal gyro drift while robot is stationary.
    for (size_t i=0;i<3;++i) bias[i]+=GYRO_BIAS_ALPHA*(sample.axes[3+i]-bias[i]);
    gyroBiasDeg=bias;
  }
  portEXIT_CRITICAL(&mux);

  if (!stamp(imuMessage.header.stamp,age)) return true; // No invented Unix timestamp.
  imuMessage.linear_acceleration.x=sample.axes[0];imuMessage.linear_acceleration.y=sample.axes[1];imuMessage.linear_acceleration.z=sample.axes[2];
  imuMessage.angular_velocity.x=MicroRos::degreesToRadians(sample.axes[3]-bias[0]);
  imuMessage.angular_velocity.y=MicroRos::degreesToRadians(sample.axes[4]-bias[1]);
  imuMessage.angular_velocity.z=MicroRos::degreesToRadians(sample.axes[5]-bias[2]);
  const bool keepSession=publish(imuPub,&imuMessage,imuHealth);
  publishedSeq=sample.sampleSeq;havePublished=true; // A failed send is counted; the next sample is newer.
  return keepSession;
}
bool publishJointStates(uint32_t now) {
  if (!encoders.initialized() || !MicroRos::encoderCalibrated(MicroRosConfig::ENCODER)) return true;
  MicroRos::EncoderSample sample;
  if (!encoders.sample(now,MicroRosConfig::ENCODER,sample) || !sample.calibrated) return true;
  if (!stamp(jointMessage.header.stamp,0)) return true;
  for (size_t i=0;i<Core::WHEEL_COUNT;++i) {
    jointPos[i]=sample.positionRad[i];
    jointVel[i]=sample.velocityRadPerSec[i];
  }
  return publish(jointPub,&jointMessage,jointHealth);
}
bool publishDiagnostics() {
  portENTER_CRITICAL(&mux);
  const auto sample=reading;const auto pwm=applied;const char *reason=stopReason;
  const bool connected=control.connected();
  portEXIT_CRITICAL(&mux);
  const bool calibrated=MicroRos::calibrated(MicroRosConfig::CALIBRATION);
  const bool encReady=encoders.initialized();
  const bool encCalibrated=encReady && MicroRos::encoderCalibrated(MicroRosConfig::ENCODER);
  const bool enabled=motorReady && Config::MOTOR_OUTPUT_ENABLED && calibrated && connected;
  std::array<int64_t,Core::WHEEL_COUNT> ticks{};
  std::array<uint64_t,Core::WHEEL_COUNT> invalid{};
  encoders.readTicks(MicroRosConfig::ENCODER,ticks,invalid);
  const bool pidOn=MicroRos::pidConfigured(MicroRosConfig::PID) && encCalibrated;
  value(0,"%s",connected?"true":"false");value(1,"%s",enabled?"true":"false");value(2,"%s",reason);
  value(3,"%s",calibrated?(pidOn?"verified_pid_closed_loop":"verified_open_loop"):"UNCONFIGURED_MOVE_BLOCKED");
  diagMessage.header.stamp={};
  const bool synchronized=stamp(diagMessage.header.stamp,0);
  value(4,"%s",synchronized?"synced":"UNSYNCED_IMU_NOT_PUBLISHED");
  value(5,"%s",imuTaskReady && sample.initialized?"true":"false");
  value(6,"%s",sample.readStatus);value(7,"%lu",static_cast<unsigned long>(sample.sampleSeq));
  value(8,"%ld",sample.hasSample?static_cast<long>(millis()-sample.lastUpdate):-1L);
  if (!MicroRosConfig::ENCODER.enabled) {
    value(9,"%s","DISABLED");
  } else if (!encReady) {
    value(9,"%s","INIT_FAILED");
  } else {
    value(9,"%s ticks=%lld,%lld,%lld,%lld inv=%llu,%llu,%llu,%llu",
          encCalibrated?"ready":"UNCALIBRATED",
          static_cast<long long>(ticks[0]),static_cast<long long>(ticks[1]),
          static_cast<long long>(ticks[2]),static_cast<long long>(ticks[3]),
          static_cast<unsigned long long>(invalid[0]),static_cast<unsigned long long>(invalid[1]),
          static_cast<unsigned long long>(invalid[2]),static_cast<unsigned long long>(invalid[3]));
  }
  for (size_t i=0;i<4;++i) value(10+i,"%d",pwm[i]);
  value(14,"%s",MicroRosConfig::USE_UART0?"Serial0_USB_UART":"Serial_NATIVE_HWCDC");
  const auto &boot=sample.startup;
  value(15,"n=%lu sda=%d scl=%d probe=%d/%d id=%d/%d begin=%d cfg=%d first=%s",
        static_cast<unsigned long>(boot.attempt),boot.sda,boot.scl,boot.probeCodes[0],boot.probeCodes[1],
        boot.identities[0],boot.identities[1],boot.beginCode,boot.settleCode,
        boot.firstFailure?boot.firstFailure:"none");
  value(16,"%lld",sample.hasSample?static_cast<long long>(boot.firstSampleMs):-1LL);
  value(17,"bank=%d/%d ptr=%d/%d rx=%d/%d read=%s code=%d direct=%d/%d",
        boot.bankCodes[0],boot.bankCodes[1],boot.pointerCodes[0],boot.pointerCodes[1],
        boot.receivedBytes[0],boot.receivedBytes[1],
        sample.lastReadFailureStage?sample.lastReadFailureStage:"none",sample.lastReadFailureCode,
        boot.directIds[0],boot.directIds[1]);
  value(18,"imu=%lu joint=%lu diag=%lu",static_cast<unsigned long>(imuHealth.errors),
        static_cast<unsigned long>(jointHealth.errors),static_cast<unsigned long>(diagHealth.errors));
  value(19,"baud=%lu sessions=%lu ping_errors=%lu sync_errors=%lu sync_age_ms=%ld",
        static_cast<unsigned long>(MicroRosConfig::BAUD),static_cast<unsigned long>(sessions),
        static_cast<unsigned long>(pingErrors),static_cast<unsigned long>(agentClock.errors),
        static_cast<long>(agentClock.ageMs(localNanos())));
  value(20,"write=%lu lost=%lu read=%lu recover=%lu wire=%d",
        static_cast<unsigned long>(sample.i2c.writeErrors),static_cast<unsigned long>(sample.i2c.writesLost),
        static_cast<unsigned long>(sample.i2c.readErrors),static_cast<unsigned long>(sample.i2c.recoveries),
        sample.i2c.lastWriteCode);
  diagStatus.level=(synchronized && calibrated && encCalibrated && sample.initialized &&
                    sample.valid && uint32_t(millis()-sample.lastUpdate)<Config::IMU_STALE_MS)?0:1;
  std::snprintf(diagText,sizeof(diagText),"%s",reason);diagStatus.message.size=std::strlen(diagText);
  return publish(diagPub,&diagMessage,diagHealth);
}
enum class State { WAIT_AGENT, CREATE, RUN, LOST, FAULT };
void rosTask(void *) {
  State state=State::WAIT_AGENT;
  using Job=MicroRos::TelemetrySchedule::Job;
  MicroRos::TelemetrySchedule schedule;
  uint32_t next=millis();
  uint8_t pingFailures=0;
  for (;;) {
    const uint32_t now=millis();
    if (state==State::WAIT_AGENT && int32_t(now-next)>=0) {
      // Drop bytes from the previous session before starting a new handshake.
      for (size_t n=0;n<4096 && serialStream().available();++n) serialStream().read();
      if (rmw_uros_ping_agent(50,2)==RMW_RET_OK) state=State::CREATE;
      else next=now+500;
    } else if (state==State::CREATE) {
      disconnected("ENTITY_CREATION");
      if (createEntities()) {
        portENTER_CRITICAL(&mux);control.connect();portEXIT_CRITICAL(&mux);
        schedule.start(millis(),agentClock.usable(localNanos()));pingFailures=0;state=State::RUN;
      } else { disconnected("ENTITY_CREATION_FAILED");state=State::LOST; }
    } else if (state==State::RUN) {
      // Service cmd_vel before each bounded transport operation.
      const auto code=rclc_executor_spin_some(&executor,RCL_MS_TO_NS(2));
      bool ok=code==RCL_RET_OK || code==RCL_RET_TIMEOUT;
      if (ok) {
        const uint32_t tick=millis();
        switch (schedule.take(tick)) {
          case Job::Ping:
            if (rmw_uros_ping_agent(25,1)==RMW_RET_OK) pingFailures=0;
            else {++pingErrors;ok=++pingFailures<3;}
            break;
          case Job::Sync:
            if (!syncClock(25)) schedule.retrySync(millis());
            break;
          case Job::Joint: ok=publishJointStates(tick);break;
          case Job::Diagnostics: ok=publishDiagnostics();break;
          case Job::Idle: ok=publishImu();break; // Returns at once without a new sample.
        }
      }
      if (!ok) {disconnected("AGENT_OR_ROS_ERROR");agentClock.reset();state=State::LOST;}
    } else if (state==State::LOST) {
      disconnected("AGENT_DISCONNECTED");agentClock.reset();cmdMessage={};
      if (cleanup()) {next=millis()+500;state=State::WAIT_AGENT;}
      else {disconnected("ENTITY_CLEANUP_FAILED_REBOOT_REQUIRED");state=State::FAULT;}
    }
    // FAULT stays stopped; never loop allocating more entities after failed cleanup.
    vTaskDelay(pdMS_TO_TICKS(state==State::RUN ? 1 : 5));
  }
}
}
void setup() {
  for (const auto &pins:Config::MOTOR_PINS) {pinMode(pins.pwm,OUTPUT);digitalWrite(pins.pwm,LOW);}
  esp_log_level_set("*",ESP_LOG_NONE);
  bool ready=true;
  for (auto &motor:motors) ready=motor.begin() && ready;
  if (ready) motorReady=xTaskCreate(motorTask,"ros-deadman",4096,nullptr,4,nullptr)==pdPASS;
  if (!motorReady) {for (auto &motor:motors) motor.stop();return;}
  if (MicroRosConfig::USE_UART0) {
    // Queue a full diagnostic frame without blocking cmd_vel handling on TX.
    Serial0.setTxBufferSize(2048);
    Serial0.begin(MicroRosConfig::BAUD);
  } else Serial.begin(MicroRosConfig::BAUD);
  set_microros_serial_transports(serialStream());
  prepareMessages();
  encoders.begin(MicroRosConfig::ENCODER);
  imuTaskReady=xTaskCreate(imuTask,"ros-imu",6144,nullptr,1,nullptr)==pdPASS;
  if (xTaskCreate(rosTask,"micro-ros",16384,nullptr,2,nullptr)!=pdPASS) disconnected("ROS_TASK_CREATE_FAILED");
}
void loop() { delay(10); }
