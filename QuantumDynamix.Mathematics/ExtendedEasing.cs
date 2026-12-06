namespace QuantumDynamix.Mathematics;

internal sealed class ExtendedEasing
{
    internal const double DefaultRate = MathFunction.DefaultExponentialRate;
    internal const double DefaultOvershoot = MathFunction.DefaultBackOvershoot;
    internal const double DefaultPeriod = MathFunction.DefaultElasticPeriod;
    private static readonly double[] BounceJoins = [4.0 / 11, 8.0 / 11, 10.0 / 11];
    private static readonly double[] BounceCentres = [0, 6.0 / 11, 9.0 / 11, 21.0 / 22];
    private static readonly double[] BounceFloors = [0, 0.75, 0.9375, 0.984375];
    private readonly Dictionary<double, double> bounceSources = [];
    private readonly double divisor;
    private readonly double frequency;

    internal KernelEasingKind Kind { get; }
    internal KernelEasingDirection Direction { get; }
    internal double Parameter { get; }
    internal double Period { get; }
    internal IReadOnlyList<double> Breakpoints { get; }
    private bool Symmetric => Kind >= KernelEasingKind.CubicSmoothstep;

    internal ExtendedEasing(KernelEasingKind kind, KernelEasingDirection direction,
        double? parameter = null, double period = DefaultPeriod)
    {
        if (!Enum.IsDefined(direction)) { throw new ArgumentOutOfRangeException(nameof(direction)); }
        Kind = kind;
        Direction = direction;
        Parameter = parameter ?? (kind == KernelEasingKind.Back ? DefaultOvershoot : DefaultRate);
        Period = period;
        if (!double.IsFinite(Parameter) || Parameter > 64 || Parameter < (kind == KernelEasingKind.Elastic ? 1.0 / 64 : 0))
        { throw new ArgumentOutOfRangeException(nameof(parameter)); }
        if (kind == KernelEasingKind.Elastic && (!double.IsFinite(period) || period < 1.0 / 64 || period > 64))
        { throw new ArgumentOutOfRangeException(nameof(period)); }
        if (kind == KernelEasingKind.Exponential) { divisor = ExpMinusOne(Parameter); }
        if (kind == KernelEasingKind.Elastic)
        {
            frequency = 2 * Math.PI / period;
            divisor = ElasticNumerator(1);
        }

        if (kind == KernelEasingKind.Bounce)
        {
            foreach (double point in BounceJoins)
            {
                if (direction == KernelEasingDirection.In) { bounceSources.Add(1 - point, point); }
                else if (direction == KernelEasingDirection.Out) { bounceSources.Add(point, point); }
                else
                {
                    bounceSources.Add((1 - point) / 2, point);
                    bounceSources.Add(0.5 + point / 2, point);
                }
            }
        }
        IEnumerable<double> points = bounceSources.Keys;
        if (!Symmetric && direction == KernelEasingDirection.InOut) { points = points.Append(0.5); }
        Breakpoints = Array.AsReadOnly(points.Order().ToArray());
    }

    internal KernelJet Evaluate(double x, KernelSide side)
    {
        if (Symmetric) { return Smooth(x); }
        double? bounce = bounceSources.TryGetValue(x, out double source) ? source : null;
        if (Direction == KernelEasingDirection.In) { return Branch(x, false, side, bounce); }
        if (Direction == KernelEasingDirection.Out) { return Branch(x, true, side, bounce); }
        if (x == 0.5 && side == KernelSide.Automatic)
        {
            KernelJet right = Branch(0, true, KernelSide.Right, null).Transform(0.5, 0.5, 2);
            KernelJet left = Branch(1, false, KernelSide.Left, null).Transform(0, 0.5, 2);
            return right.LimitOrder(ScalarCheck.Continuity(left, right, 0));
        }
        return x < 0.5 || x == 0.5 && side == KernelSide.Left
            ? Branch(2 * x, false, side, bounce).Transform(0, 0.5, 2)
            : Branch(2 * (x - 0.5), true, side, bounce).Transform(0.5, 0.5, 2);
    }

    private KernelJet Smooth(double x)
    {
        if (Kind == KernelEasingKind.SmoothShoulder) { return KernelEasing.SmoothShoulder(x); }
        if (x > 0.5) { return Smooth(1 - x).Transform(1, -1, -1); }
        double q = 1 - x;
        if (Kind == KernelEasingKind.CubicSmoothstep)
        { return new(x * x * (3 - 2 * x), 6 * x * q, 6 * (1 - 2 * x), -12); }
        return new(x * x * x * (10 + x * (-15 + 6 * x)), 30 * x * x * q * q,
            60 * x * q * (1 - 2 * x), 60 * (1 - 6 * x * q));
    }

    private KernelJet Branch(double x, bool outward, KernelSide side, double? bounce)
    {
        double u = outward ? 1 - x : x;
        double q = outward ? x : 1 - x;
        if (Kind == KernelEasingKind.Circular)
        {
            if (q == 0) { return new(outward ? 0 : 1, derivativeOrder: 0); }
            double radius = Math.Sqrt(q * (1 + u));
            double value = outward ? radius : u * u / (1 + radius);
            double second = 1 / (radius * radius * radius);
            return KernelJet.Available(value, u / radius, outward ? -second : second,
                3 * (u / radius) * (second / radius));
        }
        if (Kind == KernelEasingKind.Exponential)
        {
            if (Parameter == 0) { return new(x, 1); }
            double derivative = Math.Exp(Parameter * u) * (Parameter / divisor);
            double argument = (outward ? -Parameter : Parameter) * x;
            double relative = argument == 0 ? 1 : ExpMinusOne(argument) / argument;
            double endpointSlope = Parameter / divisor;
            double value = relative * x * (outward ? Math.Exp(Parameter) * endpointSlope : endpointSlope);
            return new(Endpoint(x, value), derivative, (outward ? -Parameter : Parameter) * derivative,
                Parameter * Parameter * derivative);
        }
        if (Kind == KernelEasingKind.Back)
        {
            double s = Direction == KernelEasingDirection.InOut ? Parameter * 1.525 : Parameter;
            double value = outward ? x * (1 + u + (1 + s) * u * u) : x * x * (x - s * q);
            double second = 6 * (1 + s) * u - 2 * s;
            return new(Endpoint(x, value), u * (3 * u + s * (3 * u - 2)),
                outward ? -second : second, 6 * (1 + s));
        }
        if (Kind == KernelEasingKind.Elastic) { return Elastic(x, outward); }
        return Bounce(x, outward, side, bounce);
    }

    private KernelJet Elastic(double x, bool outward)
    {
        double u = outward ? x : 1 - x;
        double d = Parameter;
        double w = frequency;
        double decay = Math.Exp(-d * u);
        double phase = 2 * (u / Period);
        double sine = double.SinPi(phase);
        double cosine = double.CosPi(phase);
        double endCosine = double.CosPi(2 / Period);
        double value;
        if (outward) { value = ElasticNumerator(x) / divisor; }
        else if (x <= 0.125)
        {
            double difference = 2 * double.SinPi((2 - x) / Period) * double.SinPi(x / Period)
                - ExpMinusOne(-d * x) * endCosine;
            value = decay * difference / divisor;
        }
        else { value = (decay * cosine - Math.Exp(-d) * endCosine) / divisor; }
        double factor = decay / divisor;
        double second = factor * ((w * w - d * d) * cosine - 2 * d * w * sine);
        return new(Endpoint(x, value), factor * (d * cosine + w * sine), outward ? second : -second,
            factor * ((d * d * d - 3 * d * w * w) * cosine + (3 * d * d * w - w * w * w) * sine));
    }

    private double ElasticNumerator(double x)
    {
        double sine = double.SinPi(x / Period);
        return -ExpMinusOne(-Parameter * x) + 2 * Math.Exp(-Parameter * x) * sine * sine;
    }

    private static KernelJet Bounce(double x, bool outward, KernelSide side, double? contact)
    {
        const double coefficient = 121.0 / 16;
        double u = contact ?? (outward ? x : 1 - x);
        int panel = Array.BinarySearch(BounceJoins, u);
        bool atJoin = panel >= 0;
        if (atJoin && side == KernelSide.Automatic) { return new(outward ? 1 : 0, derivativeOrder: 0); }
        panel = atJoin ? panel + ((side == KernelSide.Right) == outward ? 1 : 0) : ~panel;
        double delta = u - BounceCentres[panel];
        double value = coefficient * delta * delta + BounceFloors[panel];
        if (!outward)
        {
            value = panel == 3 ? coefficient * x * (1.0 / 11 - x) : 1 - value;
        }
        // The contact value is imposed by the shared mathematical endpoints of the parabolas.
        if (atJoin) { value = outward ? 1 : 0; }
        return new(Endpoint(x, value), 2 * coefficient * delta, (outward ? 2 : -2) * coefficient, 0);
    }

    private static double Endpoint(double x, double value) => x is 0 or 1 ? x : value;

    internal static double ExpMinusOne(double x)
    {
        if (Math.Abs(x) > 0.5) { return Math.Exp(x) - 1; }
        double term = x;
        double sum = x;
        for (int n = 2; n <= 17; n++) { term *= x / n; sum += term; }
        return sum;
    }
}
