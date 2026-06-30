#ifndef MATRIX_PRINT_H
#define MATRIX_PRINT_H

#include "matrix.h"
#include "elog.h"
#include <cstdio>

namespace matrixf
{

#define BUF_APPEND(...) buf_len += std::snprintf(s_log_buf + buf_len, sizeof(s_log_buf) - buf_len, __VA_ARGS__)

    /**
     * @brief 将列向量格式化为字符串
     * @tparam _rows 行数
     * @param vec 列向量
     * @param float_fmt 浮点数格式
     * @return 字符串
     */
    template<int _rows>
    const char* Format_Vector(const Matrixf<_rows, 1>& vec, const char* float_fmt = "%f")
    {
        static char s_log_buf[256]{};
        size_t buf_len = 0;

        BUF_APPEND("(%dx1) [", _rows);
        for (int i = 0; i < _rows; i++)
        {
            BUF_APPEND(float_fmt, vec[i][0]);
            if (i != _rows - 1)
                BUF_APPEND(", ");
        }
        BUF_APPEND("]^T");

        return s_log_buf;
    }

    /**
     * @brief 将矩阵格式化为字符串
     * @tparam _rows 行数
     * @tparam _cols 列数
     * @param mat 矩阵
     * @param float_fmt 浮点数格式
     * @return 字符串
     */
    template<int _rows, int _cols>
    const char* Format_Matrix(const Matrixf<_rows, _cols>& mat, const char* float_fmt = "%f")
    {
        if constexpr (_cols == 1)  // 列向量特化
        {
            return Format_Vector(mat, float_fmt);
        }

        static char s_log_buf[256]{};
        size_t buf_len = 0;

        BUF_APPEND("(%dx%d) [\n", _rows, _cols);
        for (int i = 0; i < _rows; i++)
        {
            BUF_APPEND("  [");
            for (int j = 0; j < _cols; j++)
            {
                BUF_APPEND(float_fmt, mat[i][j]);
                if (j != _cols - 1)
                    BUF_APPEND(", ");
            }
            BUF_APPEND("]\n");
        }
        BUF_APPEND("]\n");

        return s_log_buf;
    }

#undef BUF_APPEND

    /**
     * @brief 将矩阵格式化为字符串
     * @tparam _rows 行数
     * @tparam _cols 列数
     * @param mat 矩阵
     * @param float_fmt 浮点数格式
     * @return 字符串
     */
    template<int _rows, int _cols>
    const char* format(const Matrixf<_rows, _cols>& mat, const char* float_fmt = "%f")
    {
        return Format_Matrix(mat, float_fmt);
    }
}  // namespace matrixf

#endif  // MATRIX_PRINT_H
