namespace QuantumDynamix.Mathematics;

internal sealed record FairingRow(double Parameter, double[] Value, double[] Roughness, double Weight, double RoughnessWeight);

internal static class SplineSystems
{
    internal static (double[,] Matrix, double[] Targets) Data(ReadOnlySpan<(double Parameter, double Value, double Weight)> samples,
        int count, Func<double, double[]> basisRow)
    {
        double[,] matrix = new double[samples.Length, count];
        double[] targets = new double[samples.Length];
        for (int i = 0; i < samples.Length; i++)
        {
            var sample = samples[i];
            ScalarCheck.Finite(sample.Value, nameof(samples));
            if (!double.IsFinite(sample.Weight) || sample.Weight <= 0)
            { throw new ArgumentOutOfRangeException(nameof(samples), "Sample weights must be positive and finite."); }
            double[] row = basisRow(sample.Parameter);
            double weight = System.Math.Sqrt(sample.Weight);
            for (int j = 0; j < row.Length; j++) { matrix[i, j] = weight * row[j]; }
            targets[i] = weight * sample.Value;
        }
        return (matrix, targets);
    }

    internal static (double[,] Matrix, double[] Targets) FairingData(double[] coefficients, List<FairingRow> rows, double strength)
    {
        double[,] matrix = new double[2 * rows.Count, coefficients.Length];
        double[] rhs = new double[2 * rows.Count];
        for (int i = 0; i < rows.Count; i++)
        {
            FairingRow row = rows[i];
            double dataScale = System.Math.Sqrt(row.Weight);
            double roughScale = System.Math.Sqrt(row.Weight * row.RoughnessWeight) * System.Math.Sqrt(strength);
            for (int j = 0; j < coefficients.Length; j++)
            {
                matrix[2 * i, j] = row.Value[j] * dataScale;
                matrix[2 * i + 1, j] = row.Roughness[j] * roughScale;
            }
            rhs[2 * i] = ConstrainedLeastSquares.Dot(row.Value, coefficients) * dataScale;
        }
        return (matrix, rhs);
    }

    internal static (double Original, double Candidate) Roughness(List<FairingRow> rows, double[] original, double[]? candidate)
    {
        double before = 0;
        double after = 0;
        foreach (FairingRow row in rows)
        {
            double a = ConstrainedLeastSquares.Dot(row.Roughness, original);
            double b = candidate is null ? 0 : ConstrainedLeastSquares.Dot(row.Roughness, candidate);
            before += row.Weight * row.RoughnessWeight * a * a;
            after += row.Weight * row.RoughnessWeight * b * b;
        }
        return (before, after);
    }

    internal static List<FairingRow> FairingRows(double[] spans, int roughnessOrder, double normalization,
        int subdivisionCount, double valueScale, Func<double, double>? weightFunction,
        Func<double, int, double[]> basisRow, Func<double, (double Speed, double First, double Second)>? speedDerivatives)
    {
        if (!(normalization > 0)) { throw new ArgumentException("Smoothing region has no resolved extent."); }
        var rows = new List<FairingRow>();
        for (int span = 1; span < spans.Length; span++)
        {
            for (int subdivision = 0; subdivision < subdivisionCount; subdivision++)
            {
                double low = spans[span - 1] + (spans[span] - spans[span - 1]) * subdivision / subdivisionCount;
                double high = subdivision + 1 == subdivisionCount ? spans[span]
                    : spans[span - 1] + (spans[span] - spans[span - 1]) * (subdivision + 1) / subdivisionCount;
                foreach ((double parameter, double weight) in GaussKronrod.WeightedNodes(low, high))
                {
                    double[] value = basisRow(parameter, 0);
                    double[] roughness = new double[value.Length];
                    double a1 = normalization;
                    double a2 = 0;
                    double a3 = 0;
                    double measure = 1 / normalization;
                    if (speedDerivatives is not null)
                    {
                        (double speed, double speedRate, double speedSecond) = speedDerivatives(parameter);
                        if (!(speed > 0)) { throw new InvalidOperationException("Arc-length fairing requires a regular original curve."); }
                        a1 = normalization / speed;
                        a2 = -a1 * a1 * (speedRate / speed);
                        a3 = a1 * a1 * a1 * (3 * (speedRate / speed) * (speedRate / speed) - speedSecond / speed);
                        measure = speed / normalization;
                    }
                    double[] d1 = basisRow(parameter, 1);
                    double[] d2 = basisRow(parameter, 2);
                    double[] d3 = basisRow(parameter, 3);
                    for (int j = 0; j < value.Length; j++)
                    {
                        roughness[j] = roughnessOrder switch
                        {
                            1 => a1 * d1[j],
                            2 => a1 * a1 * d2[j] + a2 * d1[j],
                            _ => a1 * a1 * a1 * d3[j] + 3 * a1 * a2 * d2[j] + a3 * d1[j]
                        };
                    }
                    double roughnessWeight = weightFunction?.Invoke(parameter) ?? 1;
                    if (!double.IsFinite(roughnessWeight) || roughnessWeight < 0)
                    { throw new ArgumentException("Custom roughness weights must be finite and nonnegative.", nameof(weightFunction)); }
                    rows.Add(new(parameter, value, roughness, weight * measure / valueScale / valueScale, roughnessWeight));
                }
            }
        }
        return rows;
    }

}
