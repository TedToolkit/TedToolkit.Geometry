// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts turn_at and the screw surface chart in SolidCore's surface/procedural_sweep.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>A screw definition and an enclosed NURBS approximation in the same parameter chart.</summary>
/// <remarks>Evaluation uses the definition. Use <see cref="NurbsForm"/> to evaluate the approximation.</remarks>
public sealed partial class ScrewSweepNurbsForm3d : ISurface3d
{
    private readonly double[] _stations;
    private readonly double[]? _halfAngles;

    internal ScrewSweepNurbsForm3d(ScrewSweepSurface3d definition, BSplineSurface form, double bound, double[] stations,
        double[]? halfAngles = null)
    {
        Definition = definition;
        NurbsForm = form;
        FormDeviationBound = bound;
        _stations = stations;
        _halfAngles = halfAngles;
    }

    /// <summary>Gets the screw in its physical angle chart.</summary>
    public ScrewSweepSurface3d Definition { get; }

    /// <summary>Gets the profiled rational quadratic spans in the approximation chart.</summary>
    public BSplineSurface NurbsForm { get; }

    /// <summary>Gets the model-space bound on pointwise separation in the approximation chart.</summary>
    public double FormDeviationBound { get; }

    /// <summary>Gets the U parameters at the span boundaries.</summary>
    public ReadOnlySpan<double> Stations => _stations;

    /// <summary>Gets the supplied half angles in radians. An empty span means the angles follow the station widths.</summary>
    public ReadOnlySpan<double> HalfAngles => _halfAngles;

    /// <summary>Maps a spline parameter to the physical angle and the angle derivative per unit U.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The parameter is outside the spline's U domain.</exception>
    public (double Angle, double Rate) GetAngle(double parameter, SplineKnotSide side = SplineKnotSide.Right) =>
        GetSpanAngle(parameter, FindSpan(parameter, side, nameof(parameter)));

    private (double Angle, double Rate) GetSpanAngle(double parameter, int span, bool useAuthoredAngles = true)
    {
        var from = _stations[span];
        var to = _stations[span + 1];
        var width = to - from;
        var halves = useAuthoredAngles ? _halfAngles : null;
        var tau = Math.Tan(halves is not null ? halves[span] / 2 : width / 4);
        var x = tau * (2 * ((parameter - from) / width) - 1);
        var angle = from + width / 2 + 2 * Math.Atan(x);
        if (halves is null)
            angle = parameter == from || parameter == to ? parameter : Math.Clamp(angle, from, to);
        return (angle, (4 * tau / width) / (1 + x * x));
    }

    /// <summary>Maps a physical angle back to the spline parameter.</summary>
    /// <remarks>At a span boundary the right span supplies the angle, except at the last station.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The chart does not reach the angle.</exception>
    /// <exception cref="InvalidOperationException">The angle occurs in more than one span.</exception>
    public double GetParameter(double angle) => _halfAngles is { } halves
        ? FindRemappedParameter(angle, halves)
        : GetStationParameter(angle);

    private double GetStationParameter(double angle)
    {
        var span = FindSpan(angle, SplineKnotSide.Right, nameof(angle));
        var from = _stations[span];
        var to = _stations[span + 1];
        if (angle == from || angle == to)
            return angle;
        var width = to - from;
        var fraction = ((Math.Tan(((angle - from) - width / 2) / 2) / Math.Tan(width / 4)) + 1) / 2;
        return Math.Clamp(from + width * fraction, from, to);
    }

    /// <inheritdoc />
    public Point3d Evaluate(double u, double v) => Definition.EvaluateAngle(GetAngle(u).Angle, v);

    /// <inheritdoc />
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v) =>
        EvaluateWithDerivatives(u, v, SplineKnotSide.Right, SplineKnotSide.Right);

    /// <summary>Evaluates the definition in the spline chart with explicit sides at interior knots.</summary>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(
        double u, double v, SplineKnotSide sideU, SplineKnotSide sideV)
    {
        var (angle, rate) = GetAngle(u, sideU);
        var side = u == _stations[0] ? SplineKnotSide.Right : u == _stations[^1] ? SplineKnotSide.Left : sideU;
        var (point, du, dv) = _halfAngles is null
            ? Definition.EvaluateWithDerivatives(angle, v, sideU, sideV)
            : Definition.EvaluateAngleWithDerivatives(angle, v, side, sideV);
        return (point, du.Scale(rate), dv);
    }

    private double FindRemappedParameter(double angle, ReadOnlySpan<double> halves)
    {
        double? parameter = null;
        for (var i = 0; i < halves.Length; i++)
        {
            var from = _stations[i];
            var to = _stations[i + 1];
            var minimum = GetSpanAngle(from, i).Angle;
            var maximum = GetSpanAngle(to, i).Angle;
            if (!(minimum <= angle && angle <= maximum) || angle == maximum && i != halves.Length - 1)
                continue;
            if (parameter.HasValue)
                throw new InvalidOperationException("The angle occurs in more than one screw span.");
            if (angle == minimum || angle == maximum)
                parameter = angle == minimum ? from : to;
            else
            {
                var width = to - from;
                var middle = from + width / 2;
                var fraction = (Math.Tan((angle - middle) / 2) / Math.Tan(halves[i] / 2) + 1) / 2;
                parameter = Math.Clamp(from + width * fraction, from, to);
            }
        }
        return parameter ?? throw new ArgumentOutOfRangeException(nameof(angle));
    }

    private int FindSpan(double value, SplineKnotSide side, string name)
    {
        if (!(value >= _stations[0] && value <= _stations[^1]))
            throw new ArgumentOutOfRangeException(name);
        if (side is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(side));
        var index = Array.BinarySearch(_stations, value);
        return index < 0 ? ~index - 1 : Math.Clamp(index - (side == SplineKnotSide.Left ? 1 : 0), 0, _stations.Length - 2);
    }
}
