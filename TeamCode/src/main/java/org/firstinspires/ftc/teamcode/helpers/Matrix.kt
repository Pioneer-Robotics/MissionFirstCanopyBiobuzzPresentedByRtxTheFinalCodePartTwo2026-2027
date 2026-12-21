package org.firstinspires.ftc.teamcode.helpers

import kotlin.math.abs

class Matrix(val rows: Int, val cols: Int) {
    private val data = DoubleArray(rows * cols)

    operator fun get(r: Int, c: Int = 0): Double = data[r * cols + c]
    operator fun set(r: Int, c: Int, v: Double) {
        data[r * cols + c] = v
    }

    operator fun plus(o: Matrix) = build(rows, cols) { r, c -> this[r, c] + o[r, c] }
    operator fun minus(o: Matrix) = build(rows, cols) { r, c -> this[r, c] - o[r, c] }
    operator fun times(o: Matrix): Matrix {
        require(cols == o.rows) { "Cannot multiply ${rows}x$cols by ${o.rows}x${o.cols}" }
        return build(rows, o.cols) { r, c ->
            var sum = 0.0
            for (i in 0 until cols) sum += this[r, i] * o[i, c]
            sum
        }
    }

    fun transpose() = build(cols, rows) { r, c -> this[c, r] }
    fun copy() = build(rows, cols) { r, c -> this[r, c] }

    /** Gauss-Jordan elimination with partial pivoting. */
    fun inverse(): Matrix {
        require(rows == cols) { "Only square matrices can be inverted" }
        val a = copy()
        val inv = identity(rows)
        for (col in 0 until rows) {
            var pivot = col
            for (r in col + 1 until rows) if (abs(a[r, col]) > abs(a[pivot, col])) pivot = r
            check(abs(a[pivot, col]) > 1e-12) { "Singular matrix" }
            a.swapRows(col, pivot)
            inv.swapRows(col, pivot)

            val scale = a[col, col]
            for (c in 0 until cols) {
                a[col, c] = a[col, c] / scale
                inv[col, c] = inv[col, c] / scale
            }
            for (r in 0 until rows) {
                if (r == col) continue
                val factor = a[r, col]
                for (c in 0 until cols) {
                    a[r, c] = a[r, c] - factor * a[col, c]
                    inv[r, c] = inv[r, c] - factor * inv[col, c]
                }
            }
        }
        return inv
    }

    private fun swapRows(i: Int, j: Int) {
        for (c in 0 until cols) {
            val tmp = this[i, c]
            this[i, c] = this[j, c]
            this[j, c] = tmp
        }
    }

    companion object {
        fun build(rows: Int, cols: Int, f: (Int, Int) -> Double) = Matrix(rows, cols).also {
            for (r in 0 until rows) for (c in 0 until cols) it[r, c] = f(r, c)
        }
        fun identity(n: Int) = build(n, n) { r, c -> if (r == c) 1.0 else 0.0 }
        fun diag(vararg v: Double) = build(v.size, v.size) { r, c -> if (r == c) v[r] else 0.0 }
        fun vector(vararg v: Double) = build(v.size, 1) { r, _ -> v[r] }
    }
}
