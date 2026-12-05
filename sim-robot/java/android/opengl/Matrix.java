package android.opengl;

import java.util.Arrays;

/** Desktop implementation of the matrix operations used by FTC orientation initialization. */
public final class Matrix {
    private Matrix() {}

    public static void setIdentityM(float[] matrix, int offset) {
        Arrays.fill(matrix, offset, offset + 16, 0);
        for (int i = 0; i < 4; i++) {
            matrix[offset + i * 5] = 1;
        }
    }

    public static void multiplyMM(float[] result, int resultOffset, float[] left, int leftOffset,
                                  float[] right, int rightOffset) {
        float[] product = new float[16];
        for (int column = 0; column < 4; column++) {
            for (int row = 0; row < 4; row++) {
                for (int i = 0; i < 4; i++) {
                    product[column * 4 + row] += left[leftOffset + i * 4 + row]
                            * right[rightOffset + column * 4 + i];
                }
            }
        }
        System.arraycopy(product, 0, result, resultOffset, product.length);
    }
}
