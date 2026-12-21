// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts N_SrfExtractPatch and N_SrfSplit in NL_SrfTool.cpp, USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Extracts an exact rectangular patch in the original parameterization.</summary>
    /// <param name="domain">A UV rectangle of positive width and height inside the active domain.</param>
    /// <returns>The patch clamped on all four edges, or this surface when it is already clamped and the domains match.</returns>
    /// <remarks>At the patch boundary both positions and first partials are taken from inside the patch.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The rectangle is empty, degenerate, or outside the active surface domain.</exception>
    /// <exception cref="ArithmeticException">A boundary cannot be represented with finite controls and positive weights.</exception>
    public BSplineSurface Extract(Bounds2d domain)
    {
        var u = DomainU;
        var v = DomainV;
        var min = domain.Min;
        var max = domain.Max;
        if (!(u.Start <= min.X && min.X < max.X && max.X <= u.End &&
              v.Start <= min.Y && min.Y < max.Y && max.Y <= v.End))
            throw new ArgumentOutOfRangeException(nameof(domain), "Use a positive rectangle inside the active surface domain.");

        return ExtractAxis(alongU: true, domain.U).ExtractAxis(alongU: false, domain.V);
    }

    /// <summary>Splits the surface at an interior U parameter.</summary>
    /// <param name="parameter">A finite parameter strictly inside the active U domain.</param>
    /// <param name="snapTolerance">Zero uses the exact parameter. A positive finite distance snaps to the first active knot strictly within that distance.</param>
    /// <returns>The lower- and higher-U pieces, clamped at their shared edge.</returns>
    /// <remarks>Exterior knots at the original edges are preserved. Positions and first partials at the cut are evaluated from inside each piece.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid, or the input or snapped parameter is outside the open U domain.</exception>
    public (BSplineSurface Lower, BSplineSurface Upper) SplitU(double parameter, double snapTolerance = 0) =>
        SplitAxis(alongU: true, parameter, snapTolerance);

    /// <summary>Splits the surface at an interior V parameter.</summary>
    /// <param name="parameter">A finite parameter strictly inside the active V domain.</param>
    /// <param name="snapTolerance">Zero uses the exact parameter. A positive finite distance snaps to the first active knot strictly within that distance.</param>
    /// <returns>The lower- and higher-V pieces, clamped at their shared edge.</returns>
    /// <remarks>Exterior knots at the original edges are preserved. Positions and first partials at the cut are evaluated from inside each piece.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid, or the input or snapped parameter is outside the open V domain.</exception>
    public (BSplineSurface Lower, BSplineSurface Upper) SplitV(double parameter, double snapTolerance = 0) =>
        SplitAxis(alongU: false, parameter, snapTolerance);

    private BSplineSurface ExtractAxis(bool alongU, ParameterInterval interval)
    {
        var knots = alongU ? _knotsU : _knotsV;
        if (knots[0] == interval.Min && knots[^1] == interval.Max)
            return this;

        return EditControlLines(alongU, line => (line.Extract(interval), null)).First!;
    }

    private (BSplineSurface Lower, BSplineSurface Upper) SplitAxis(bool alongU, double parameter, double snapTolerance)
    {
        var (lower, upper) = EditControlLines(alongU, line => line.Split(parameter, snapTolerance));
        return (lower!, upper!);
    }

    private (BSplineSurface? First, BSplineSurface? Second) EditControlLines(bool alongU,
        Func<BSplineCurve, (BSplineCurve? First, BSplineCurve? Second)> edit)
    {
        var lineCount = alongU ? _countV : ControlPointCountU;
        var lineLength = alongU ? ControlPointCountU : _countV;
        var knots = alongU ? _knotsU : _knotsV;
        var degree = alongU ? DegreeU : DegreeV;
        var stride = alongU ? _countV : 1;
        var points = new Point3d[lineLength];
        var weights = _weights.Length == 0 ? [] : new double[lineLength];
        EditedAxisNet? first = null;
        EditedAxisNet? second = null;
        for (var line = 0; line < lineCount; line++)
        {
            var start = alongU ? line : line * _countV;
            for (var i = 0; i < lineLength; i++)
            {
                points[i] = _controlPoints[start + i * stride];
                if (weights.Length != 0)
                    weights[i] = _weights[start + i * stride];
            }

            // Each row or column undergoes the same one-dimensional knot operation.
            // The curve editor blends the Cartesian controls with their rational weights.
            var edited = edit(BSplineCurve.FromControlNet(degree, points, knots, weights));
            if (edited.First is not { } primary)
                return default;
            first ??= new(primary, lineCount, alongU);
            first.WriteLine(line, primary);
            if (edited.Second is { } other)
            {
                second ??= new(other, lineCount, alongU);
                second.WriteLine(line, other);
            }
        }

        return (first!.Build(this), second?.Build(this));
    }

    private sealed class EditedAxisNet(BSplineCurve firstLine, int lineCount, bool alongU)
    {
        private readonly int _degree = firstLine.Degree;
        private readonly double[] _knots = firstLine.Knots.ToArray();
        private readonly Point3d[] _points = new Point3d[checked(lineCount * firstLine.ControlPoints.Length)];
        private readonly double[] _weights = firstLine.Weights.IsEmpty ? [] : new double[checked(lineCount * firstLine.Weights.Length)];

        public void WriteLine(int line, BSplineCurve curve)
        {
            var length = curve.ControlPoints.Length;
            var start = alongU ? line : line * length;
            var stride = alongU ? lineCount : 1;
            for (var i = 0; i < length; i++)
            {
                _points[start + i * stride] = curve.ControlPoints[i];
                if (_weights.Length != 0)
                    _weights[start + i * stride] = curve.Weights[i];
            }
        }

        public BSplineSurface Build(BSplineSurface source) =>
            FromControlNet(alongU ? _degree : source.DegreeU, alongU ? source.DegreeV : _degree, _points,
                alongU ? _knots : source._knotsU, alongU ? source._knotsV : _knots, _weights);
    }
}
