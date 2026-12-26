#include <cnoid/EigenUtil>
#include <cnoid/RateGyroSensor>
#include <cnoid/Rotor>
#include <cnoid/SimpleController>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <mutex>
#include <thread>

using namespace cnoid;

namespace {

const double maxVelocity[] = { 2.000, 2.0, 2.0, 1.047 };
const double pgain[] = { 0.020, 0.1, 0.1, 0.010 };
const double dgain[] = { 0.005, 0.1, 0.1, 0.001 };

}

class YourDroneController : public SimpleController
{
public:
    virtual bool initialize(SimpleControllerIO* io) override;
    virtual bool start() override;
    virtual bool control() override;
    virtual void stop() override;

private:
    BodyPtr ioBody;
    DeviceList<Rotor> rotors;
    RateGyroSensor* gyroSensor;
    Vector4 zprev;
    Vector4 dzprev;
    Vector2 xprev;
    Vector2 dxprev;
    double timeStep;
    bool isPoweredOn;

    rclcpp::Node::SharedPtr node;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscription;
    geometry_msgs::msg::Twist command;
    rclcpp::executors::StaticSingleThreadedExecutor::UniquePtr executor;
    std::thread executorThread;
    std::mutex commandMutex;
    std::string topicName;
    std::string controllerName;

    Vector4 getZRPY() const;
    Vector2 getXY() const;
};


bool YourDroneController::initialize(SimpleControllerIO* io)
{
    ioBody = io->body();
    rotors = ioBody->devices();
    if(rotors.size() != 4){
        io->os() << "YourDroneController requires four rotors, but found " << rotors.size() << "." << std::endl;
        return false;
    }
    gyroSensor = ioBody->findDevice<RateGyroSensor>("GyroSensor");
    if(!gyroSensor){
        io->os() << "Rate gyro sensor GyroSensor is not found." << std::endl;
        return false;
    }

    controllerName = io->controllerName();
    topicName = "cmd_vel";
    auto options = io->options();
    for(size_t i = 0; i + 1 < options.size(); ++i){
        if(options[i] == "topic"){
            topicName = options[i + 1];
            break;
        }
    }

    io->enableInput(ioBody->rootLink(), Link::LinkPosition);
    io->enableInput(gyroSensor);

    for(auto& rotor : rotors){
        io->enableInput(rotor);
    }

    zprev = getZRPY();
    dzprev = Vector4::Zero();
    xprev = getXY();
    dxprev = Vector2::Zero();

    timeStep = io->timeStep();
    isPoweredOn = true;
    command = geometry_msgs::msg::Twist();

    return true;
}


bool YourDroneController::start()
{
    node = std::make_shared<rclcpp::Node>(controllerName);

    subscription = node->create_subscription<geometry_msgs::msg::Twist>(
        topicName, 1, [this](const geometry_msgs::msg::Twist::SharedPtr msg){
            std::lock_guard<std::mutex> lock(commandMutex);
            command = *msg;
        });

    executor = std::make_unique<rclcpp::executors::StaticSingleThreadedExecutor>();
    executor->add_node(node);
    executorThread = std::thread([this](){ executor->spin(); });

    return true;
}


bool YourDroneController::control()
{
    geometry_msgs::msg::Twist cmd;
    {
        std::lock_guard<std::mutex> lock(commandMutex);
        cmd = command;
    }
    double velocity[] = { cmd.linear.z, cmd.linear.y, cmd.linear.x, cmd.angular.z };
    for(int i = 0; i < 4; ++i){
        double limit = maxVelocity[i];
        velocity[i] = std::clamp(velocity[i], -limit, limit);
        if(std::abs(velocity[i] / limit) < 0.2){
            velocity[i] = 0.0;
        }
    }

    Vector4 z = getZRPY();
    Vector4 dz = (z - zprev) / timeStep;
    dz.tail<3>() = gyroSensor->w();
    Vector4 ddz = (dz - dzprev) / timeStep;

    Vector2 x = getXY();
    Vector2 dx = (x - xprev) / timeStep;
    Vector2 ddx = (dx - dxprev) / timeStep;
    Vector2 dxLocal = Eigen::Rotation2Dd(-z[3]) * dx;
    Vector2 ddxLocal = Eigen::Rotation2Dd(-z[3]) * ddx;

    double cc = cos(z[1]) * cos(z[2]);
    double gc = ioBody->mass() * 9.80665 / 4.0 / cc;

    if((fabs(degree(z[1])) > 45.0) || (fabs(degree(z[2])) > 45.0)){
        isPoweredOn = false;
    }

    Vector4 fz;
    for(int i = 0; i < 4; ++i){
        if(i == 0 || i == 3){
            fz[i] = (velocity[i] - dz[i]) * pgain[i] - ddz[i] * dgain[i];
        } else {
            int axis = 2 - i;
            double angle = velocity[i] - dxLocal[axis] - ddxLocal[axis];
            if(i == 1){
                angle = -angle;
            }
            fz[i] = (angle - z[i]) * pgain[i] - dz[i] * dgain[i];
        }
    }
    zprev = z;
    dzprev = dz;
    xprev = x;
    dxprev = dx;

    static const double ATD[] = { -1.0, 1.0, -1.0, 1.0 };
    double thr[4] = { 0.0 };
    if(isPoweredOn){
        thr[0] = gc + fz[0] - fz[1] - fz[2] - fz[3];
        thr[1] = gc + fz[0] + fz[1] - fz[2] + fz[3];
        thr[2] = gc + fz[0] + fz[1] + fz[2] - fz[3];
        thr[3] = gc + fz[0] - fz[1] + fz[2] + fz[3];
    }

    for(size_t i = 0; i < rotors.size(); ++i){
        auto rotor = rotors[i];
        rotor->force() = thr[i];
        rotor->torque() = ATD[i] * thr[i];
        rotor->notifyStateChange();
    }

    return true;
}


void YourDroneController::stop()
{
    if(executor){
        executor->cancel();
        executorThread.join();
        executor->remove_node(node);
        executor.reset();
        subscription.reset();
        node.reset();
    }
}


Vector4 YourDroneController::getZRPY() const
{
    auto T = ioBody->rootLink()->position();
    double z = T.translation().z();
    Vector3 rpy = rpyFromRot(T.rotation());
    return Vector4(z, rpy[0], rpy[1], rpy[2]);
}


Vector2 YourDroneController::getXY() const
{
    auto p = ioBody->rootLink()->translation();
    return Vector2(p.x(), p.y());
}


CNOID_IMPLEMENT_SIMPLE_CONTROLLER_FACTORY(YourDroneController)
