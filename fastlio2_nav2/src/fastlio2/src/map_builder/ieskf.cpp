#include "ieskf.h"

#include <type_traits>
#include <utility>

namespace
{

M3D skewSymmetric(const V3D &v)
{
    M3D m;
    m << 0.0, -v.z(), v.y(),
        v.z(), 0.0, -v.x(),
        -v.y(), v.x(), 0.0;
    return m;
}

M3D leftJacobianSO3(const V3D &phi)
{
    const double theta_sq = phi.squaredNorm();
    const M3D phi_hat = skewSymmetric(phi);
    const M3D phi_hat_sq = phi_hat * phi_hat;

    M3D J = M3D::Identity();
    if (theta_sq < 1e-12) {
        J += 0.5 * phi_hat + (1.0 / 6.0) * phi_hat_sq;
        return J;
    }

    const double theta = std::sqrt(theta_sq);
    const double a = (1.0 - std::cos(theta)) / theta_sq;
    const double b = (theta - std::sin(theta)) / (theta_sq * theta);
    J += a * phi_hat + b * phi_hat_sq;
    return J;
}

M3D leftJacobianInverseSO3(const V3D &phi)
{
    const double theta_sq = phi.squaredNorm();
    const M3D phi_hat = skewSymmetric(phi);
    const M3D phi_hat_sq = phi_hat * phi_hat;

    M3D J_inv = M3D::Identity();
    if (theta_sq < 1e-12) {
        J_inv -= 0.5 * phi_hat + (1.0 / 12.0) * phi_hat_sq;
        return J_inv;
    }

    const double theta = std::sqrt(theta_sq);
    const double half_theta = 0.5 * theta;
    const double cot_half_theta = std::cos(half_theta) / std::sin(half_theta);
    const double c = (1.0 / theta_sq) - (0.5 * cot_half_theta / theta);
    J_inv -= 0.5 * phi_hat;
    J_inv += c * phi_hat_sq;
    return J_inv;
}

template <typename T, typename = void>
struct has_left_jacobian : std::false_type
{
};

template <typename T>
struct has_left_jacobian<T, std::void_t<decltype(T::leftJacobian(std::declval<V3D>()))>> : std::true_type
{
};

template <typename T, typename = void>
struct has_left_jacobian_inverse : std::false_type
{
};

template <typename T>
struct has_left_jacobian_inverse<T, std::void_t<decltype(T::leftJacobianInverse(std::declval<V3D>()))>> : std::true_type
{
};

template <typename T>
M3D jrImpl(const V3D &inp, std::true_type)
{
    return T::leftJacobian(inp).transpose();
}

template <typename T>
M3D jrImpl(const V3D &inp, std::false_type)
{
    return leftJacobianSO3(inp).transpose();
}

template <typename T>
M3D jrInvImpl(const V3D &inp, std::true_type)
{
    return T::leftJacobianInverse(inp).transpose();
}

template <typename T>
M3D jrInvImpl(const V3D &inp, std::false_type)
{
    return leftJacobianInverseSO3(inp).transpose();
}

}  // namespace

M3D Jr(const V3D &inp)
{
    return jrImpl<Sophus::SO3d>(inp, has_left_jacobian<Sophus::SO3d>{});
}
M3D JrInv(const V3D &inp)
{
    return jrInvImpl<Sophus::SO3d>(inp, has_left_jacobian_inverse<Sophus::SO3d>{});
}

void State::operator+=(const V21D &delta)
{
    r_wi *= Sophus::SO3d::exp(delta.segment<3>(0)).matrix();
    t_wi += delta.segment<3>(3);
    r_il *= Sophus::SO3d::exp(delta.segment<3>(6)).matrix();
    t_il += delta.segment<3>(9);
    v += delta.segment<3>(12);
    bg += delta.segment<3>(15);
    ba += delta.segment<3>(18);
}

V21D State::operator-(const State &other) const
{
    V21D delta = V21D::Zero();
    delta.segment<3>(0) = Sophus::SO3d(other.r_wi.transpose() * r_wi).log();
    delta.segment<3>(3) = t_wi - other.t_wi;
    delta.segment<3>(6) = Sophus::SO3d(other.r_il.transpose() * r_il).log();
    delta.segment<3>(9) = t_il - other.t_il;
    delta.segment<3>(12) = v - other.v;
    delta.segment<3>(15) = bg - other.bg;
    delta.segment<3>(18) = ba - other.ba;
    return delta;
}

std::ostream &operator<<(std::ostream &os, const State &state)
{
    os << "==============START===============" << std::endl;
    os << "r_wi: " << state.r_wi.eulerAngles(2, 1, 0).transpose() << std::endl;
    os << "t_il: " << state.t_il.transpose() << std::endl;
    os << "r_il: " << state.r_il.eulerAngles(2, 1, 0).transpose() << std::endl;
    os << "t_wi: " << state.t_wi.transpose() << std::endl;
    os << "v: " << state.v.transpose() << std::endl;
    os << "bg: " << state.bg.transpose() << std::endl;
    os << "ba: " << state.ba.transpose() << std::endl;
    os << "g: " << state.g.transpose() << std::endl;
    os << "===============END================" << std::endl;

    return os;
}

void IESKF::predict(const Input &inp, double dt, const M12D &Q)
{
    V21D delta = V21D::Zero();
    delta.segment<3>(0) = (inp.gyro - m_x.bg) * dt;
    delta.segment<3>(3) = m_x.v * dt;
    delta.segment<3>(12) = (m_x.r_wi * (inp.acc - m_x.ba) + m_x.g) * dt;

    m_F.setIdentity();
    m_F.block<3, 3>(0, 0) = Sophus::SO3d::exp(-(inp.gyro - m_x.bg) * dt).matrix();
    m_F.block<3, 3>(0, 15) = -Jr((inp.gyro - m_x.bg) * dt) * dt;
    m_F.block<3, 3>(3, 12) = Eigen::Matrix3d::Identity() * dt;
    m_F.block<3, 3>(12, 0) = -m_x.r_wi * Sophus::SO3d::hat(inp.acc - m_x.ba) * dt;
    m_F.block<3, 3>(12, 18) = -m_x.r_wi * dt;

    m_G.setZero();
    m_G.block<3, 3>(0, 0) = -Jr((inp.gyro - m_x.bg) * dt) * dt;
    m_G.block<3, 3>(12, 3) = -m_x.r_wi * dt;
    m_G.block<3, 3>(15, 6) = Eigen::Matrix3d::Identity() * dt;
    m_G.block<3, 3>(18, 9) = Eigen::Matrix3d::Identity() * dt;

    m_x += delta;
    m_P = m_F * m_P * m_F.transpose() + m_G * Q * m_G.transpose();
}

void IESKF::update()
{
    State predict_x = m_x;
    SharedState shared_data;
    shared_data.iter_num = 0;
    shared_data.res = 1e10;
    V21D delta = V21D::Zero();
    M21D H = M21D::Identity();
    V21D b;

    for (size_t i = 0; i < m_max_iter; i++)
    {
        m_loss_func(m_x, shared_data);
        if (!shared_data.valid)
            break;
        H.setZero();
        b.setZero();
        delta = m_x - predict_x;
        M21D J = M21D::Identity();
        J.block<3, 3>(0, 0) = JrInv(delta.segment<3>(0));
        J.block<3, 3>(6, 6) = JrInv(delta.segment<3>(6));
        H += J.transpose() * m_P.inverse() * J;
        b += J.transpose() * m_P.inverse() * delta;

        H.block<12, 12>(0, 0) += shared_data.H;
        b.block<12, 1>(0, 0) += shared_data.b;

        delta = -H.inverse() * b;

        m_x += delta;
        shared_data.iter_num += 1;

        if (m_stop_func(delta))
            break;
    }

    M21D L = M21D::Identity();
    // L.block<3, 3>(0, 0) = JrInv(delta.segment<3>(0));
    // L.block<3, 3>(6, 6) = JrInv(delta.segment<3>(6));
    L.block<3, 3>(0, 0) = Jr(delta.segment<3>(0));
    L.block<3, 3>(6, 6) = Jr(delta.segment<3>(6));
    m_P = L * H.inverse() * L.transpose();
}
