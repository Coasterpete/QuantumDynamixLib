using System;
using System.Linq;
using QuantumDynamix.Mathematics;

namespace QuantumDynamix.Physics;

internal sealed partial class ExactCoulombCertificate
{
    private static Interval IntersectBounds(Interval a, Interval b)
    {
        Interval result = new(System.Math.Max(a.Low, b.Low), System.Math.Min(a.High, b.High));
        return result.IsFinite ? result : throw new ArithmeticException("Inconsistent comparison coordinate bounds.");
    }

    // Discover four pairs by identical comparison slip rows. Try both ends of
    // each equal-roll pair as the outer axle. No ordering of contacts is assumed.
    private Interval[]? ContractPairs(Rational[][] c, Interval[] momentum, Interval[] zeros, Interval mu)
    {
        const int rank = 16;
        var pairs = Enumerable.Range(0, 8).GroupBy(i => Array.FindIndex(c, 8, 16,
            row => SameRow(row, c[8 + 2 * i]))).Select(g => g.ToArray()).ToArray();
        if (pairs.Length != 4 || pairs.Any(p => p.Length != 2)) { return null; }
        Rational[] Mean(int[] p, int sign) => c[p[1]].Zip(c[p[0]],
            (a, b) => (a + Rational.FromDouble(sign) * b) / Two).ToArray();
        var roll = pairs.Select(p => Mean(p, -1)).ToArray();
        var mean = pairs.Select(p => Mean(p, 1)).ToArray();
        Rational[] Lateral(int i) => c[8 + 2 * pairs[i][0]];
        foreach (int a in Enumerable.Range(0, 4))
        foreach (int b in Enumerable.Range(0, 4))
        foreach (int d in Enumerable.Range(0, 4))
        {
            if (a == b || a == d || b == d || !SameRow(roll[a], roll[b])) { continue; }
            int e = 6 - a - b - d;
            if (!SameRow(roll[d], roll[e])) { continue; }
            Charge(4L * rank * rank * rank);
            // y = (A,D,B,R,S,La,Ld,Lb,longitudinals), z = map*y.
            var transform = new[] { mean[a], mean[d], mean[b], roll[a], roll[d],
                Lateral(a), Lateral(d), Lateral(b) }.Concat(
                Enumerable.Range(0, 8).Select(i => c[9 + 2 * i])).Select(row => row.ToArray()).ToArray();
            if (InvertComparisonBasis(transform) is not { } map) { continue; }
            Rational[] Express(Rational[] row) => Enumerable.Range(0, rank)
                .Select(j => Dot(row, map.Select(x => x[j]).ToArray())).ToArray();
            Rational[] normal = Express(mean[e]), lateral = Express(Lateral(e));
            Rational ratio = normal[1];
            Rational u = lateral[3], v = lateral[4];
            // C = B + r(D-A), Lc = Lb + r(Ld-La) + uR + vS.
            var expected = Unit(rank, 2);
            expected[0] = -ratio;
            expected[1] = ratio;
            var slip = Unit(rank, 7);
            slip[3] = u;
            slip[4] = v;
            slip[5] = -ratio;
            slip[6] = ratio;
            if (ratio.Sign <= 0 || !SameRow(normal, expected) || !SameRow(lateral, slip)) { continue; }
            var k = new Interval[rank];
            for (int i = 0; i < rank; i++)
            for (int j = 0; j < rank; j++) { k[i] += map[j][i].Enclose() * momentum[j]; }
            Interval r = ratio.Enclose(), inner = k[2];
            // P_A=k0+r P_C, P_D=k1-r P_C, P_B+P_C=k2.
            Interval pc = new(0, inner.High);
            Interval pa = k[0] + r * pc, pd = k[1] - r * pc;
            if (!(inner.Low > 0 && pa.Low > 0 && pd.Low > 0)) { continue; }
            // |fC| <= (mu*(PB+PC)+|fB+fC|)/2 by the two friction disks.
            double fcMax = (Interval.Half * (mu * inner + Interval.Point(k[7].AbsoluteMaximum))).High;
            Interval fc = new(-fcMax, fcMax);
            if (!((k[3] - u.Enclose() * fc).AbsoluteMaximum < pa.Low
                && (k[4] - v.Enclose() * fc).AbsoluteMaximum < pd.Low)) { continue; }
            Interval Drag(int g) => Interval.Point(k[8 + pairs[g][0]].AbsoluteMaximum)
                + Interval.Point(k[8 + pairs[g][1]].AbsoluteMaximum);
            // Outside the shared zero band both slips have the same sign.
            // Disk saturation then requires |sum f| >= mu sum p - sum |long|.
            if (!((k[5] + r * fc).AbsoluteMaximum < (mu * pa - Drag(a)).Low
                && (k[6] - r * fc).AbsoluteMaximum < (mu * pd - Drag(d)).Low
                && k[7].AbsoluteMaximum < (mu * inner - Drag(b) - Drag(e)).Low)) { continue; }

            Interval Threshold(int g) => Interval.Half * (zeros[pairs[g][1]] - zeros[pairs[g][0]]);
            Interval first = Hull(Threshold(a), Threshold(b)), second = Hull(Threshold(d), Threshold(e));
            Interval Floor(int g, Interval tilt) => Maximum(zeros[pairs[g][0]] + tilt, zeros[pairs[g][1]] - tilt);
            Interval Band(int g) => Hull(zeros[8 + 2 * pairs[g][0]], zeros[8 + 2 * pairs[g][1]]);
            var y = new Interval[rank];
            y[0] = Floor(a, first);
            y[1] = Floor(d, second);
            y[2] = Maximum(Floor(b, first), Floor(e, second) - r * (y[1] - y[0]));
            y[3] = first;
            y[4] = second;
            y[5] = Band(a);
            y[6] = Band(d);
            y[7] = Hull(Band(b), Band(e) - r * (y[6] - y[5]) - u.Enclose() * first - v.Enclose() * second);
            // Independent longitudinal components are retained from the prior
            // ball until the zero-force / zero-slip sweeps.
            var result = new Interval[rank];
            for (int i = 0; i < rank; i++)
            {
                if (map[i].Skip(8).Any(x => !x.IsZero)) { result[i] = new(double.NegativeInfinity, double.PositiveInfinity); continue; }
                for (int j = 0; j < 8; j++) { result[i] += map[i][j].Enclose() * y[j]; }
            }
            return result;
        }
        return null;

        static Interval Hull(Interval x, Interval y) => new(System.Math.Min(x.Low, y.Low), System.Math.Max(x.High, y.High));
        static Interval Maximum(Interval x, Interval y) => new(System.Math.Max(x.Low, y.Low), System.Math.Max(x.High, y.High));
    }
}
