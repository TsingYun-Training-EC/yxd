#include "matrix_util.h"

#include <cmath>

Matrixf<2, 2> matrixf::RotationMatrix(float theta)
{
    Matrixf<2, 2> result{};

    result[0][0] = result[1][1] = cos(theta);
    result[0][1] = -sin(theta);
    result[1][0] = sin(theta);

    return result;
}
