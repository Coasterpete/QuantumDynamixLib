namespace QuantumDynamix.Mathematics;

/// <summary>One contribution to a sparse matrix.</summary>
/// <param name="Row">Zero-based row index.</param>
/// <param name="Column">Zero-based column index.</param>
/// <param name="Value">Finite coefficient in the caller's units.</param>
public readonly record struct SparseMatrixEntry(int Row, int Column, double Value);

/// <summary>An immutable compressed-row matrix. Concurrent read-only operations are supported.</summary>
public sealed class SparseMatrix
{
    private readonly int[] rowOffsets;
    private readonly int[] columns;
    private readonly double[] values;

    /// <summary>Number of rows.</summary>
    public int RowCount => rowOffsets.Length - 1;

    /// <summary>Number of columns.</summary>
    public int ColumnCount { get; }

    /// <summary>Number of stored coefficients after summation of duplicate contributions.</summary>
    public int NonzeroCount => values.Length;

    private SparseMatrix(int columnCount, int[] rowOffsets, int[] columns, double[] values)
    {
        ColumnCount = columnCount;
        this.rowOffsets = rowOffsets;
        this.columns = columns;
        this.values = values;
    }

    /// <summary>Copies finite contributions, sums duplicates in a deterministic order, and drops exact zeros.</summary>
    /// <param name="rowCount">Positive number of rows.</param>
    /// <param name="columnCount">Positive number of columns.</param>
    /// <param name="entries">Matrix contributions, including both halves of a symmetric matrix.</param>
    /// <exception cref="ArithmeticException">The sum of duplicate coefficients exceeds the finite range.</exception>
    public static SparseMatrix Create(int rowCount, int columnCount, IEnumerable<SparseMatrixEntry> entries)
    {
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(rowCount);
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(columnCount);
        ArgumentNullException.ThrowIfNull(entries);
        var ordered = entries.ToArray();
        foreach (SparseMatrixEntry entry in ordered)
        {
            if ((uint)entry.Row >= (uint)rowCount || (uint)entry.Column >= (uint)columnCount || !double.IsFinite(entry.Value))
                throw new ArgumentException("Contributions need in-range indices and finite coefficients.", nameof(entries));
        }

        Array.Sort(ordered, static (a, b) =>
        {
            int row = a.Row.CompareTo(b.Row);
            if (row != 0) return row;
            int column = a.Column.CompareTo(b.Column);
            return column != 0 ? column : a.Value.CompareTo(b.Value);
        });
        var offsets = new int[checked(rowCount + 1)];
        var columnIndices = new List<int>();
        var coefficients = new List<double>();
        int first = 0;
        while (first < ordered.Length)
        {
            SparseMatrixEntry entry = ordered[first];
            int last = first + 1;
            while (last < ordered.Length && ordered[last].Row == entry.Row && ordered[last].Column == entry.Column) last++;
            double value = Sum(ordered.AsSpan(first, last - first));
            if (value != 0)
            {
                columnIndices.Add(entry.Column);
                coefficients.Add(value);
                offsets[entry.Row + 1]++;
            }
            first = last;
        }
        for (int row = 1; row < offsets.Length; row++) offsets[row] += offsets[row - 1];
        return new(columnCount, offsets, columnIndices.ToArray(), coefficients.ToArray());
    }

    /// <summary>Gets the coefficient at a zero-based row and column, including implicit zero.</summary>
    public double this[int row, int column]
    {
        get
        {
            ArgumentOutOfRangeException.ThrowIfNegative(row);
            ArgumentOutOfRangeException.ThrowIfGreaterThanOrEqual(row, RowCount);
            ArgumentOutOfRangeException.ThrowIfNegative(column);
            ArgumentOutOfRangeException.ThrowIfGreaterThanOrEqual(column, ColumnCount);
            int index = Array.BinarySearch(columns, rowOffsets[row], rowOffsets[row + 1] - rowOffsets[row], column);
            return index < 0 ? 0 : values[index];
        }
    }

    /// <summary>Multiplies the matrix by a vector into a nonoverlapping caller-owned buffer.</summary>
    /// <param name="vector">Exactly <see cref="ColumnCount"/> finite inputs.</param>
    /// <param name="result">Exactly <see cref="RowCount"/> outputs. A numerical failure may leave partial values.</param>
    /// <exception cref="ArithmeticException">A computed row exceeds the finite range.</exception>
    public void Multiply(ReadOnlySpan<double> vector, Span<double> result)
    {
        if (vector.Length != ColumnCount || result.Length != RowCount || vector.Overlaps(result))
            throw new ArgumentException("Vector and output must have matching dimensions and distinct storage.");
        foreach (double value in vector)
            if (!double.IsFinite(value)) throw new ArgumentException("Vector must be finite.", nameof(vector));

        MultiplyCore(vector, result);
        foreach (double value in result)
            if (!double.IsFinite(value)) throw new ArithmeticException("Sparse matrix product exceeds the finite range.");
    }

    internal void MultiplyCore(ReadOnlySpan<double> vector, Span<double> result)
    {
        for (int row = 0; row < RowCount; row++)
        {
            double sum = 0;
            for (int index = rowOffsets[row]; index < rowOffsets[row + 1]; index++)
                sum += values[index] * vector[columns[index]];
            result[row] = sum;
        }
    }

    internal double MaxAbsCoefficient()
    {
        double scale = 0;
        foreach (double value in values) scale = Math.Max(scale, Math.Abs(value));
        return scale;
    }

    internal SparseMatrix Normalize(double scale)
    {
        if (scale == 1) return this;
        var normalized = new double[values.Length];
        for (int i = 0; i < values.Length; i++) normalized[i] = values[i] / scale;
        return new(ColumnCount, rowOffsets, columns, normalized);
    }

    internal double ScaledInfinityNorm(double scale)
    {
        double norm = 0;
        for (int row = 0; row < RowCount; row++)
        {
            double sum = 0;
            for (int index = rowOffsets[row]; index < rowOffsets[row + 1]; index++)
                sum += Math.Abs(values[index]) / scale;
            norm = Math.Max(norm, sum);
        }
        return norm;
    }

    internal bool IsSymmetric()
    {
        for (int row = 0; row < RowCount; row++)
            for (int index = rowOffsets[row]; index < rowOffsets[row + 1]; index++)
                if (this[columns[index], row] != values[index]) return false;
        return true;
    }

    private static double Sum(ReadOnlySpan<SparseMatrixEntry> contributions)
    {
        if (contributions.Length == 1) return contributions[0].Value;
        double scale = Math.Max(Math.Abs(contributions[0].Value), Math.Abs(contributions[^1].Value));
        if (scale == 0) return 0;
        double sum = 0;
        double correction = 0;
        foreach (SparseMatrixEntry entry in contributions)
        {
            double value = entry.Value / scale;
            double next = sum + value;
            correction += Math.Abs(sum) >= Math.Abs(value) ? (sum - next) + value : (value - next) + sum;
            sum = next;
        }
        double result = (sum + correction) * scale;
        if (!double.IsFinite(result)) throw new ArithmeticException("Duplicate coefficient sum exceeds the finite range.");
        return result;
    }
}
