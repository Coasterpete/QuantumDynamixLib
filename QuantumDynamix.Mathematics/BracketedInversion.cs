namespace QuantumDynamix.Mathematics;

internal readonly record struct Inversion(double Parameter, double Residual, double EstimatedError,
    int Iterations, double Low, double High, bool Converged);

internal static class BracketedInversion
{
    internal static Inversion Solve(double low, double high, double parameter, double tolerance, int maximumIterations,
        Func<double, (double Residual, double Error)> measure, Func<double, double> speed) =>
        Solve(low, high, parameter, tolerance, maximumIterations, (measure, speed),
            static (callbacks, x) => callbacks.measure(x), static (callbacks, x) => callbacks.speed(x));

    internal static Inversion Solve<T>(double low, double high, double parameter, double tolerance, int maximumIterations,
        T state, Func<T, double, (double Residual, double Error)> measure, Func<T, double, double> speed)
    {
        double residual = double.PositiveInfinity;
        double error = 0;
        int iterations = 0;
        for (int iteration = 0; iteration < maximumIterations; iteration++)
        {
            iterations = iteration + 1;
            (residual, error) = measure(state, parameter);
            if (System.Math.Abs(residual) + error <= tolerance)
            {
                return new(parameter, residual, error, iterations, low, high, true);
            }

            if (residual > 0) { high = parameter; } else { low = parameter; }
            double derivative = speed(state, parameter);
            double next = derivative > 0 ? parameter - residual / derivative : double.NaN;
            if (!double.IsFinite(next) || next <= low || next >= high) { next = low + (high - low) / 2; }
            if (!(next > low && next < high)) { break; }
            parameter = next;
        }

        return new(parameter, residual, error, iterations, low, high, false);
    }
}
