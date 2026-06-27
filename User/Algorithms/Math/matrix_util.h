#ifndef MATRIX_UTIL_H
#define MATRIX_UTIL_H

#include "matrix.h"

namespace matrixf
{
    /**
     * @brief 旋转矩阵
     * @param theta 角度 (rad)
     * @return 旋转矩阵
     */
    Matrixf<2, 2> RotationMatrix(float theta);

    /**
     * @brief 求矩阵的 Moore-Penrose 伪逆 (仅适用于满秩矩阵)
     * @param mat 输入矩阵
     * @return 伪逆矩阵计算结果 (输入矩阵不满秩时，返回零矩阵)
     */
    template<int _rows, int _cols>
    Matrixf<_cols, _rows> Pinv_NonSingular(const Matrixf<_rows, _cols>& mat)
    {
        if constexpr (_rows > _cols)  // 对列满秩: A⁺ = (AᵀA)⁻¹Aᵀ
        {
            auto mat_trans = mat.trans();
            auto ata = mat_trans * mat;
            auto ata_inv = matrixf::inv(ata);

            // 检查(AᵀA)是否奇异: matrixf::inv() 在奇异时返回零矩阵
            bool singular = true;
            for (int i = 0; i < _cols; i++)
            {
                // 非奇异矩阵的逆的迹不会为零
                if (fabs(ata_inv[i][i]) > 1e-12f)
                {
                    singular = false;
                    break;
                }
            }

            if (singular)
            {
                return matrixf::zeros<_cols, _rows>();
            }
            else
            {
                return ata_inv * mat_trans;
            }
        }
        else if constexpr (_rows == _cols)  // 对方阵: A⁺ = A⁻¹
        {
            return matrixf::inv(mat);
        }
        else  // 对行满秩: A⁺ = ((Aᵀ)⁺)ᵀ，直接复用
        {
            return Pinv_NonSingular(mat.trans()).trans();
        }
    }
}  // namespace matrixf

#endif  // MATRIX_UTIL_H
