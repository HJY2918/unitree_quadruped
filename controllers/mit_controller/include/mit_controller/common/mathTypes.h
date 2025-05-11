/**********************************************************************
 Copyright (c) 2020-2023, Unitree Robotics.Co.Ltd. All rights reserved.
***********************************************************************/
#ifndef MATHTYPES_H
#define MATHTYPES_H

#include <eigen3/Eigen/Dense>

/************************/
/******** Vector ********/
/************************/
// 2x1 Vector
using Vec2 = Eigen::Matrix<double, 2, 1>;

// 3x1 Vector
using Vec3 = Eigen::Matrix<double, 3, 1>;

// 4x1 Vector
using Vec4 = Eigen::Matrix<double, 4, 1>;

// 6x1 Vector
using Vec6 = Eigen::Matrix<double, 6, 1>;

// 13x1 Vector
using Vec13 = Eigen::Matrix<double, 13, 1>;

// Quaternion
using Quat = Eigen::Matrix<double, 4, 1>;

// 4x1 Integer Vector
using VecInt4 = Eigen::Matrix<int, 4, 1>;

// 12x1 Vector
using Vec12 = Eigen::Matrix<double, 12, 1>;

// 18x1 Vector
using Vec18 = Eigen::Matrix<double, 18, 1>;

// Dynamic Length Vector
using VecX = Eigen::Matrix<double, Eigen::Dynamic, 1>;

/************************/
/******** Matrix ********/
/************************/
// Rotation Matrix
using RotMat = Eigen::Matrix<double, 3, 3>;

// Homogenous Matrix
using HomoMat = Eigen::Matrix<double, 4, 4>;

// 2x2 Matrix
using Mat2 = Eigen::Matrix<double, 2, 2>;

// 3x3 Matrix
using Mat3 = Eigen::Matrix<double, 3, 3>;

// 3x3 Identity Matrix
#define I3 Eigen::MatrixXd::Identity(3, 3)

// 3x4 Matrix, each column is a 3x1 vector
using Vec34 = Eigen::Matrix<double, 3, 4>;

// 6x6 Matrix
using Mat6 = Eigen::Matrix<double, 6, 6>;

// 12x12 Matrix
using Mat12 = Eigen::Matrix<double, 12, 12>;

// 12x12 Identity Matrix
#define I12 Eigen::MatrixXd::Identity(12, 12)

// 18x18 Identity Matrix
#define I18 Eigen::MatrixXd::Identity(18, 18)

// Dynamic Size Matrix
using MatX = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic>;

/************************/
/****** Functions *******/
/************************/
// 将Vec12类型的向量转换为Vec34类型的向量
inline Vec34 vec12ToVec34(Vec12 vec12) {
  Vec34 vec34;
  for (int i(0); i < 4; ++i) {
    vec34.col(i) = vec12.segment(3 * i, 3);
  }
  return vec34;
}

inline Vec12 vec34ToVec12(Vec34 vec34) {
  Vec12 vec12;
  for (int i(0); i < 4; ++i) {
    vec12.segment(3 * i, 3) = vec34.col(i);
  }
  return vec12;
}


inline Eigen::MatrixXd kron(const Eigen::MatrixXd &A, const Eigen::MatrixXd &B) {
  // 获取 A 和 B 的大小
  int ma = A.rows(), na = A.cols();
  int mb = B.rows(), nb = B.cols();
  
  // 结果矩阵的大小是 (ma * mb) x (na * nb)
  Eigen::MatrixXd K(ma * mb, na * nb);
  K.setZero();
  
  // 使用 Kronecker 积定义计算
  for (int i = 0; i < ma; ++i) {
      for (int j = 0; j < na; ++j) {
          K.block(i * mb, j * nb, mb, nb) = A(i, j) * B;  // 将 A(i,j) 和 B 的积放置在 K 的相应位置
      }
  }
  
  return K;
}


inline Eigen::MatrixXd N_skew(const Vec3 &v) {
  Eigen::MatrixXd N(9,3);
  N.setZero();
  double d = v(0), e = v(1), f = v(2);
  N << 0, 0, 0, 
      e, -d, 0, 
      f, 0, -d,
      -e, d, 0,
      0, 0, 0,
      0, f, -e,
      -f, 0, d,
      0, -f, e,
      0, 0, 0;

  return N;
}


inline Eigen::VectorXd vec(const Eigen::MatrixXd &A) {
  return Eigen::Map<const Eigen::VectorXd>(A.data(), A.size());
}

inline Eigen::Vector3d VeeMap(const Eigen::Matrix3d &A) {
  Eigen::Vector3d v;
  v << -A(1, 2), A(0, 2), -A(0, 1);
  return v;
}

inline Eigen::Vector3d Log(const Eigen::Matrix3d &R) {
  Eigen::Vector3d w;
  double cosValue = R.trace() / 2.0 - 1 / 2.0;
  if (cosValue > 1.0f) {
    cosValue = 1.0f;
  } else if (cosValue < -1.0f) {
    cosValue = -1.0f;
  }

  const double angle = acos(cosValue);
  Eigen::Vector3d v;

  if (fabs(angle) < 1e-5) {
    v = Vec3(0, 0, 0);
  } else if (fabs(angle - M_PI) < 1e-5) { // pi附近的特殊情况，感觉有点问题
      v = angle * Vec3(R(0, 0) + 1, R(0, 1), R(0, 2)) /
            sqrt(2 * (1 + R(0, 0)));
  } else {
      v = angle / (2.0f * sin(angle)) *
            Vec3(R(2, 1) - R(1, 2), R(0, 2) - R(2, 0), R(1, 0) - R(0, 1));
  }

  // if (theta != 0) {
  //   Eigen::Vector3d v = VeeMap(R - R.transpose()) / (2.0 * sin(theta));
  //   w = v * theta;
  // } else {
  //   w = Eigen::Vector3d::Zero();
  // } 
  // return w;
  return v;
}




#endif  // MATHTYPES_H