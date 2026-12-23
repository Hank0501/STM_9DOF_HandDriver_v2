#include <math.h>
#include <string.h>
#include "my_finger.h"

/**
 * @brief  Apply a homogeneous transformation matrix to a point.
 * @param  tf_AB Transformation from frame B to frame A
 * @param  p_B Point in frame B (3x1 vector)
 * @param  p_A Point in frame A (3x1 vector)
 * @retval  None
 * @note This function computes < p_A = tf_AB * p_B >
 */
void applyTransformation(const Transformation *tf_AB, const float p_B[3], float p_A[3])
{
    float temp[3];
    applyRotation(tf_AB->R, p_B, temp);
    p_A[0] = temp[0] + tf_AB->p[0];
    p_A[1] = temp[1] + tf_AB->p[1];
    p_A[2] = temp[2] + tf_AB->p[2];
}

/**
 * @brief  Apply a rotation matrix to a vector.
 * @param  rot_AB Rotation matrix from frame B to frame A (3x3 matrix)
 * @param  v_B Vector in frame B (3x1 vector)
 * @param  v_A Vector in frame A (3x1 vector)
 * @retval  None
 * @note This function computes < v_A = rot_AB * v_B >
 */
void applyRotation(const float rot_AB[3][3], const float v_B[3], float v_A[3])
{
    float temp[3];
    for (int i = 0; i < 3; i++)
    {
        temp[i] = rot_AB[i][0] * v_B[0] + rot_AB[i][1] * v_B[1] + rot_AB[i][2] * v_B[2];
    }
    memcpy(v_A, temp, sizeof(temp));
}

/**
 * @brief  Computes the inverse of homogeneous transformaiton matrix.
 * @param  tf The original transformation (from frame B to frame A)
 * @param  result Resultant transformation (from frame A to frame B)
 * @retval  None
 * @note This function computes < result = inverse( tf ) >
 */
void inverseTransform(const Transformation *tf, Transformation *result)
{
    // inv(tf) = [ [trsp(R), -trsp(R) * p];
    //             [   0   ,      1      ] ]
    float R_trsp[3][3];
    float p_temp[3];
    matTrsp3x3(tf->R, R_trsp);
    applyRotation(R_trsp, tf->p, p_temp); // p_temp = R_trsp * p

    result->p[0] = -p_temp[0];
    result->p[1] = -p_temp[1];
    result->p[2] = -p_temp[2];
    memcpy(result->R, R_trsp, sizeof(R_trsp));
}

/**
 * @brief  Computes the combined transformation from two given homogeneous transformation matrices.
 * @param  tf1 First transformation (from frame B to frame A)
 * @param  tf2 Second transformation (from frame C to frame B)
 * @param  result Resultant transformation (from frame C to frame A)
 * @retval  None
 * @note This function computes < result = tf1 * tf2 >
 */
void multiplyTransform(const Transformation *tf1, const Transformation *tf2, Transformation *result)
{
    float temp_p[3];
    float temp_R[3][3];
    matMul3x3(tf1->R, tf2->R, temp_R);
    applyRotation(tf1->R, tf2->p, temp_p);

    temp_p[0] = temp_p[0] + tf1->p[0];
    temp_p[1] = temp_p[1] + tf1->p[1];
    temp_p[2] = temp_p[2] + tf1->p[2];

    memcpy(result->p, temp_p, sizeof(temp_p));
    memcpy(result->R, temp_R, sizeof(temp_R));
}

/**
 * @brief  Compute matrix multiplication of two 3x3 matrices
 * @param  mat1 First 3x3 matrix
 * @param  mat2 Second 3x3 matrix
 * @param  result Resultant 3x3 matrix
 * @retval  None
 * @note This function computes < result = mat1 * mat2 >
 */
void matMul3x3(const float mat1[3][3], const float mat2[3][3], float result[3][3])
{
    float temp[3][3] = {0};
    for (int i = 0; i < 3; i++)
    {
        for (int j = 0; j < 3; j++)
        {
            for (int k = 0; k < 3; k++)
            {
                temp[i][j] += mat1[i][k] * mat2[k][j];
            }
        }
    }
    memcpy(result, temp, sizeof(temp));
}

/**
 * @brief  Apply the skew operation to a 3D vector
 * @param  vec 3D vector
 * @param  skew_mat Skew matrix result
 * @retval  None
 */
void vec2matSkew(const float vec[3], float skew_mat[3][3])
{
    skew_mat[0][0] = 0.0f;
    skew_mat[0][1] = -vec[2];
    skew_mat[0][2] = vec[1];
    skew_mat[1][0] = vec[2];
    skew_mat[1][1] = 0.0f;
    skew_mat[1][2] = -vec[0];
    skew_mat[2][0] = -vec[1];
    skew_mat[2][1] = vec[0];
    skew_mat[2][2] = 0.0f;
}

// void transform2Param(Transformation *tf)
// {
//     // Clamp r31 to avoid numerical issues
//     float r31 = tf->R[2][0];
//     if (r31 > 1.0)
//         r31 = 1.0;
//     if (r31 < -1.0)
//         r31 = -1.0;

//     // Pitch (θ)
//     float pitch = asin(-r31);
//     float cos_pitch = cos(pitch);
//     float roll;
//     float yaw;

//     // ---------- Non-singular case ----------
//     if (fabs(cos_pitch) > 1e-6)
//     {
//         roll = atan2(tf->R[2][1], tf->R[2][2]);
//         yaw = atan2(tf->R[1][0], tf->R[0][0]);
//     }
//     // ---------- Singular case (gimbal lock) ----------
//     else
//     {
//         // Fix roll = 0
//         roll = 0.0f;

//         if (r31 < 0) // pitch = +90 deg
//         {
//             // sin(pitch) = +1 → r31 = -1
//             yaw = atan2(-tf->R[0][1], tf->R[1][1]);
//         }
//         else // pitch = -90 deg
//         {
//             // sin(pitch) = -1 → r31 = +1
//             yaw = atan2(tf->R[0][1], tf->R[1][1]);
//         }
//     }
// }

void transform2Param(const Transformation *tf, float param[6])
{
    // Position
    param[0] = tf->p[0]; // x
    param[1] = tf->p[1]; // y
    param[2] = tf->p[2]; // z

    // ZYX Euler angles extracted from rotation matrix R
    // R = Rz(yaw) * Ry(pitch) * Rx(roll)
    //
    // R = | R[0][0]  R[0][1]  R[0][2] |   | cYcP   cYsPsR-sYcR   cYsPcR+sYsR |
    //     | R[1][0]  R[1][1]  R[1][2] | = | sYcP   sYsPsR+cYcR   sYsPcR-cYsR |
    //     | R[2][0]  R[2][1]  R[2][2] |   | -sP         cPsR           cPcR   |

    float r00 = tf->R[0][0], r10 = tf->R[1][0], r20 = tf->R[2][0];
    float r11 = tf->R[1][1], r12 = tf->R[1][2];
    float r21 = tf->R[2][1], r22 = tf->R[2][2];

    float cos_pitch = sqrtf(r00 * r00 + r10 * r10);

    float roll, pitch, yaw;

    if (cos_pitch < 1e-6f)
    {
        // Gimbal lock: pitch ≈ ±90°
        // yaw 與 roll 退化，令 yaw = 0，由 R[1][1], R[1][2] 解 roll
        yaw = 0.0f;
        pitch = atan2f(-r20, cos_pitch);
        roll = atan2f(-r12, r11);
    }
    else
    {
        yaw = atan2f(r10, r00);
        pitch = atan2f(-r20, cos_pitch);
        roll = atan2f(r21, r22);
    }

    param[3] = roll;  // rotation about X
    param[4] = pitch; // rotation about Y
    param[5] = yaw;   // rotation about Z
}

/**
 * @brief  Compute transformation matrix from the pos-attitude parameter
 * @param  param the pos-attitude parameter, [x, y, z, roll, pitch, yaw], in ZYX order
 * @param  tf the output Transformation ptr
 * @retval  None
 */
void param2Transform(const float param[6], Transformation *tf)
{
    tf->p[0] = param[0];
    tf->p[1] = param[1];
    tf->p[2] = param[2];

    float roll = param[3];
    float pitch = param[4];
    float yaw = param[5];

    // Compute rotation matrix from roll, pitch, yaw
    float cr = cosf(roll);
    float sr = sinf(roll);
    float cp = cosf(pitch);
    float sp = sinf(pitch);
    float cy = cosf(yaw);
    float sy = sinf(yaw);

    tf->R[0][0] = cy * cp;
    tf->R[0][1] = cy * sp * sr - sy * cr;
    tf->R[0][2] = cy * sp * cr + sy * sr;
    tf->R[1][0] = sy * cp;
    tf->R[1][1] = sy * sp * sr + cy * cr;
    tf->R[1][2] = sy * sp * cr - cy * sr;
    tf->R[2][0] = -sp;
    tf->R[2][1] = cp * sr;
    tf->R[2][2] = cp * cr;
}

/**
 * @brief  Compute the transpose of a 3x3 matrix
 * @param  mat Original 3x3 matrix
 * @param  mat_trsp Transposed 3x3 matrix
 * @retval  None
 */
void matTrsp3x3(const float mat[3][3], float mat_trsp[3][3])
{
    float temp[3][3];
    for (int i = 0; i < 3; i++)
    {
        for (int j = 0; j < 3; j++)
        {
            temp[i][j] = mat[j][i];
        }
    }
    memcpy(mat_trsp, temp, sizeof(temp));
}

/**
 * @brief  Computes the cross product of two 3D vectors.
 * @param  vec1 First vector (3x1)
 * @param  vec2 Second vector (3x1)
 * @param  result Resultant vector (3x1)
 * @retval  None
 * @note This function computes < result = (vec1) X (vec2) >
 */
void crossProduct(const float vec1[3], const float vec2[3], float result[3])
{
    float temp[3];
    temp[0] = vec1[1] * vec2[2] - vec1[2] * vec2[1];
    temp[1] = vec1[2] * vec2[0] - vec1[0] * vec2[2];
    temp[2] = vec1[0] * vec2[1] - vec1[1] * vec2[0];

    memcpy(result, temp, sizeof(temp));
}

/**
 * @brief  Computes the inner product of two vectors.
 * @param  vec1 First vector
 * @param  vec2 Second vector
 * @param  size Size of the vectors
 * @param  result Resultant scalar
 */
float innerProduct(const float *vec1, const float *vec2, int size)
{
    float sum = 0.0f;
    for (int i = 0; i < size; i++)
    {
        sum += vec1[i] * vec2[i];
    }
    return sum;
}

/**
 * @brief  Compute transformation matrix from DH parameters.
 * @param  alpha DH parameter alpha, in rad
 * @param  d     DH parameter d, in mm
 * @param  a     DH parameter a, in mm
 * @param  theta DH parameter theta, in rad
 * @param  tf_matrix Pointer to the Transformation structure to store the result
 * @retval  None
 */
void getTransformMatrix(const float alpha, const float d, const float a, const float theta, Transformation *tf_matrix)
{
    tf_matrix->R[0][0] = cosf(theta);
    tf_matrix->R[0][1] = -sinf(theta) * cosf(alpha);
    tf_matrix->R[0][2] = sinf(theta) * sinf(alpha);
    tf_matrix->p[0] = a * cosf(theta);

    tf_matrix->R[1][0] = sinf(theta);
    tf_matrix->R[1][1] = cosf(theta) * cosf(alpha);
    tf_matrix->R[1][2] = -cosf(theta) * sinf(alpha);
    tf_matrix->p[1] = a * sinf(theta);

    tf_matrix->R[2][0] = 0.0f;
    tf_matrix->R[2][1] = sinf(alpha);
    tf_matrix->R[2][2] = cosf(alpha);
    tf_matrix->p[2] = d;
}
