// 垫片: tf 四元数工具（RPY→四元数, 标准公式）
#pragma once
#include <cmath>
#include <geometry_msgs/Vector3.h>
namespace tf {
inline geometry_msgs::Quaternion createQuaternionMsgFromRollPitchYaw(double r, double p, double y) {
    const double cr = cos(r*0.5), sr = sin(r*0.5), cp = cos(p*0.5), sp = sin(p*0.5),
                 cy = cos(y*0.5), sy = sin(y*0.5);
    geometry_msgs::Quaternion q;
    q.w = cr*cp*cy + sr*sp*sy;
    q.x = sr*cp*cy - cr*sp*sy;
    q.y = cr*sp*cy + sr*cp*sy;
    q.z = cr*cp*sy - sr*sp*cy;
    return q;
}
}

namespace tf {
struct Vector3 { double x=0,y=0,z=0; Vector3()=default;
    Vector3(double a,double b,double c):x(a),y(b),z(c){} void setValues(double a,double b,double c){x=a;y=b;z=c;} };
struct Quaternion { double x=0,y=0,z=0,w=1;
    Quaternion()=default; Quaternion(double W,double X,double Y,double Z):x(X),y(Y),z(Z),w(W){}
    void setW(double v){w=v;} void setX(double v){x=v;} void setY(double v){y=v;} void setZ(double v){z=v;} };
struct Transform { Vector3 translation; Quaternion rotation;
    void setOrigin(const Vector3&v){translation=v;} void setRotation(const Quaternion&q){rotation=q;} };
struct StampedTransform : Transform {
    std_msgs::Time stamp_; std::string frame_id_, child_frame_id_;
    StampedTransform() = default;
    StampedTransform(const Transform &t, const std_msgs::Time &s,
                     const std::string &f, const std::string &c)
        : Transform(t), stamp_(s), frame_id_(f), child_frame_id_(c) {}
};
class TransformBroadcaster {
public:
    template <typename M> void sendTransform(const M&) const {}
};
}
