package org.firstinspires.ftc.teamcode.helpers

import org.firstinspires.ftc.teamcode.helpers.MathUtils.normalizeRadians

/**
 * Generic Kalman filter class
 * @param angleStates indices of state entries that are angles (radians)
 */
class KalmanFilter(
    initialState: Matrix,
    initialCovariance: Matrix,
    private val angleStates: Set<Int> = emptySet()
) {
    var x: Matrix = wrap(initialState)
        private set
    var p: Matrix = initialCovariance.copy()
        private set

    /**
     * @param f state transition matrix
     * @param q process noise added during this step
     * @param predicted new state
     */
    fun predict(f: Matrix, q: Matrix, predicted: Matrix = f * x) {
        x = wrap(predicted)
        p = f * p * f.transpose() + q
    }

    /**
     * @param z measurement vector
     * @param h maps state to measurement
     * @param r measurement noise covariance
     * @param angleRows indices of measurement entries that are angles
     * @param gate maximum squared Mahalanobis distance before rejecting as an outlier
     * @return false if the measurement was rejected
     */
    fun update(
        z: Matrix,
        h: Matrix,
        r: Matrix,
        angleRows: Set<Int> = emptySet(),
        gate: Double = Double.POSITIVE_INFINITY,
        expected: Matrix = h * x
    ): Boolean {
        val y = z - expected
        for (i in angleRows) y[i, 0] = normalizeRadians(y[i])

        val sInv = (h * p * h.transpose() + r).inverse()
        val distanceSq = (y.transpose() * sInv * y)[0]
        if (!(distanceSq <= gate)) return false // also rejects NaN

        val k = p * h.transpose() * sInv
        x = wrap(x + k * y)
        val iKH = Matrix.identity(x.rows) - k * h
        p = iKH * p * iKH.transpose() + k * r * k.transpose()
        return true
    }

    fun reset(state: Matrix, covariance: Matrix) {
        x = wrap(state)
        p = covariance.copy()
    }

    private fun wrap(s: Matrix) = s.copy().also {
        for (i in angleStates) it[i, 0] = normalizeRadians(it[i])
    }
}
