// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's prism/path_export.rs.

using System.Collections.Immutable;
using Scalar = TedToolkit.Geometry.PlanarProfileRecognition.EllipseScalar;

namespace TedToolkit.Geometry;

/// <summary>Converts planar profiles into exact analytic, spline, and bulged geometry for a writer.</summary>
public static partial class PlanarPathExport
{
    /// <summary>The separate maximum for source pieces, output shapes, and accumulated polyline vertices.</summary>
    public const int MaximumPathItems = 200_000;
    private const double DegreesPerRadian = 180 / Math.PI;

    /// <summary>Checks the original path and output style before attempting a conversion.</summary>
    /// <param name="segments">The original pieces in order.</param>
    /// <param name="style">The target representation.</param>
    /// <param name="arcTolerance">The requested fitting distance when the style is lines and arcs.</param>
    /// <exception cref="PlanarPathExportException">A piece, budget, or option is outside the admitted range.</exception>
    public static void ValidatePath(ReadOnlySpan<PlanarProfileSegment> segments, PlanarPathStyle style = PlanarPathStyle.Exact,
        double arcTolerance = 1e-7)
    {
        if (style is not (PlanarPathStyle.Exact or PlanarPathStyle.BulgedPolyline or PlanarPathStyle.LinesAndArcs))
            throw new PlanarPathExportException("The planar path style is invalid.");
        if (style == PlanarPathStyle.LinesAndArcs && !(double.IsFinite(arcTolerance) && arcTolerance >= 1e-9))
            throw new PlanarPathExportException("The arc tolerance must be finite and at least 1e-9.");
        if (segments.Length > MaximumPathItems)
            throw new PlanarPathExportException("The input piece budget is exceeded.");
        for (var i = 0; i < segments.Length; i++)
            ValidatePiece(segments[i], i, segments.Length);
    }

    /// <summary>Checks one source piece and preserves its supplied location in any refusal.</summary>
    /// <exception cref="PlanarPathExportException">The source piece is outside the admitted range.</exception>
    public static void ValidatePiece(PlanarProfileSegment segment, int pieceIndex, int pieceCount)
    {
        var location = new PieceLocation(pieceIndex, pieceCount);
        switch (segment)
        {
            case ProfileArc arc:
                var end = arc.StartAngleRadians + arc.SweepRadians;
                if (!(double.IsFinite(arc.StartAngleRadians) && Math.Abs(arc.SweepRadians) is > 0 and <= Math.Tau &&
                      double.IsFinite(end) && end != arc.StartAngleRadians &&
                      double.IsFinite(arc.StartAngleRadians * DegreesPerRadian) && double.IsFinite(end * DegreesPerRadian) &&
                      PlanarGeometry.HasFiniteCircleSupport(arc.Center, arc.Radius) && Finite(arc.Start) && Finite(arc.End)))
                    throw location.Refuse("The circular arc is invalid or outside the finite export range.");
                break;
            case ProfileConic conic:
                if (!(conic.Weight > 0 && double.IsFinite(conic.Weight) && Finite(conic.Start) &&
                      Finite(conic.Apex) && Finite(conic.End)))
                    throw location.Refuse("The rational quadratic has invalid controls or weight.");
                break;
            case ProfileBezier bezier when bezier.Controls.All(Finite):
            case ProfileLine line when Finite(line.Start) && Finite(line.End):
                break;
            default:
                throw location.Refuse("The source piece has an unsupported form or a nonfinite coordinate.");
        }
    }

    /// <summary>Converts the supplied path while retaining its source piece order and original coordinates.</summary>
    /// <param name="segments">The source boundary segments in traversal order.</param>
    /// <param name="closed">Permits whole-loop recognition and an explicit closing flag for exactly joined polylines.</param>
    /// <param name="style">The output representation. Free-form fitting precedes the lines-and-arcs style.</param>
    /// <param name="encoding">Optional callbacks that certify writer representability.</param>
    /// <param name="arcTolerance">The requested fitting distance when the style is lines and arcs.</param>
    /// <returns>The complete sequence of export shapes.</returns>
    /// <exception cref="PlanarPathExportException">Geometry, encoding, or the selected style refuses a piece.</exception>
    public static ImmutableArray<PlanarPathShape> ConvertPath(ReadOnlySpan<PlanarProfileSegment> segments, bool closed,
        PlanarPathStyle style = PlanarPathStyle.Exact, PlanarPathEncoding? encoding = null, double arcTolerance = 1e-7)
    {
        ValidatePath(segments, style, arcTolerance);
        var writer = encoding ?? PlanarPathEncoding.Default;
        if (closed && RecognizeAdmitted(new([.. segments]), style, writer) is { } whole)
            return [whole];
        if (style == PlanarPathStyle.BulgedPolyline)
            return BuildPolylines(segments, closed, writer);
        if (style == PlanarPathStyle.LinesAndArcs)
            foreach (var segment in segments)
                if (segment is not (ProfileLine or ProfileArc))
                    throw new PlanarPathExportException("Free-form arc fitting must precede the lines-and-arcs conversion.");
        var result = ImmutableArray.CreateBuilder<PlanarPathShape>(segments.Length);
        for (var i = 0; i < segments.Length; i++)
            result.Add(Exact(segments[i], new(i, segments.Length), writer));
        return result.MoveToImmutable();
    }

    /// <summary>Recognizes one complete analytic shape without converting individual pieces.</summary>
    /// <returns>A circle or ellipse, or null when the loop requires piecewise representation.</returns>
    /// <exception cref="PlanarPathExportException">The source or writer refuses required geometry.</exception>
    public static PlanarPathShape? RecognizeLoop(PlanarProfileLoop loop, PlanarPathStyle style = PlanarPathStyle.Exact,
        PlanarPathEncoding? encoding = null, double arcTolerance = 1e-7)
    {
        ArgumentNullException.ThrowIfNull(loop);
        ValidatePath(loop.Segments.AsSpan(), style, arcTolerance);
        return RecognizeAdmitted(loop, style, encoding ?? PlanarPathEncoding.Default);
    }

    /// <summary>Converts one original piece and reports any refusal at the supplied source location.</summary>
    /// <exception cref="PlanarPathExportException">The source or writer refuses the piece.</exception>
    public static PlanarPathShape ConvertPiece(PlanarProfileSegment segment, int pieceIndex, int pieceCount,
        PlanarPathEncoding? encoding = null)
    {
        ValidatePiece(segment, pieceIndex, pieceCount);
        return Exact(segment, new(pieceIndex, pieceCount), encoding ?? PlanarPathEncoding.Default);
    }

    private static PlanarPathShape? RecognizeAdmitted(PlanarProfileLoop loop, PlanarPathStyle style, PlanarPathEncoding writer)
    {
        if (PlanarProfileRecognition.RecognizeCircle(loop) is { } circle)
        {
            var piece = new PieceLocation(0, loop.Segments.Length);
            if (EncodedPoint(circle.Center, writer) is null)
                throw piece.Refuse("The circle centre cannot be encoded.");
            RequireEncodedPositive(circle.Radius, writer.Length, piece, "circle radius");
            return new PlanarPathShape.Circle(circle);
        }
        if (style == PlanarPathStyle.LinesAndArcs || PlanarProfileRecognition.RecognizeEllipse(loop) is not { } ellipse)
            return null;
        if (loop.Segments[0] is ProfileConic conic && PlanarProfileRecognition.RecognizeEllipseArc(conic) is { } first)
        {
            var a = ellipse.MajorSemiAxis;
            var b = first.Ellipse.MajorSemiAxis;
            if (a.MaximumMagnitude > 0 && b.MaximumMagnitude > 0 &&
                Divide(a, a.MaximumMagnitude).Dot(Divide(b, b.MaximumMagnitude)) < 0)
                ellipse = ellipse with { MajorSemiAxis = -a };
        }
        var arc = new ProfileEllipseArc(ellipse, 0, Math.Tau);
        return EllipseFits(arc, writer) ? new PlanarPathShape.Ellipse(arc) : null;
    }

    private static PlanarPathShape Exact(PlanarProfileSegment segment, PieceLocation location, PlanarPathEncoding writer)
    {
        switch (segment)
        {
            case ProfileLine line:
                var a = EncodedPoint(line.Start, writer) ?? throw location.Refuse("The line endpoint cannot be encoded.");
                var b = EncodedPoint(line.End, writer) ?? throw location.Refuse("The line endpoint cannot be encoded.");
                if (line.Start != line.End && a == b)
                    throw location.Refuse("The line endpoints collapse at writer precision.");
                return new PlanarPathShape.Line(line.Start, line.End);
            case ProfileArc arc:
                return ExactArc(arc, location, writer);
            case ProfileConic conic:
                if (PlanarProfileRecognition.RecognizeEllipseArc(conic) is { } fit)
                {
                    var start = Wrap(Math.Min(fit.StartAngleRadians, fit.EndAngleRadians), writer.TurnSnapRadians);
                    var end = Wrap(Math.Max(fit.StartAngleRadians, fit.EndAngleRadians), writer.TurnSnapRadians);
                    var e = new ProfileEllipseArc(fit.Ellipse, start, end);
                    if (EllipseFits(e, writer))
                        return new PlanarPathShape.Ellipse(e);
                }
                RequireEncodedPositive(conic.Weight, writer.Dimensionless, location, "conic weight");
                return ExactSpline([conic.Start, conic.Apex, conic.End], conic.Weight == 1 ? [] : [1, conic.Weight, 1], location, writer);
            case ProfileBezier bezier:
                return ExactSpline(bezier.Controls, [], location, writer);
            default:
                throw location.Refuse("The path piece has an unsupported form.");
        }
    }

    private static PlanarPathShape ExactArc(ProfileArc arc, PieceLocation location, PlanarPathEncoding writer)
    {
        if (EncodedPoint(arc.Center, writer) is null)
            throw location.Refuse("The arc centre cannot be encoded.");
        RequireEncodedPositive(arc.Radius, writer.Length, location, "arc radius");
        var support = new ProfileCircle(arc.Center, arc.Radius);
        if (Math.Abs(arc.SweepRadians) == Math.Tau)
            return new PlanarPathShape.Circle(support);
        var end = arc.StartAngleRadians + arc.SweepRadians;
        var d0 = PlanarGeometry.PositiveRemainder(Math.Min(end, arc.StartAngleRadians) * DegreesPerRadian, 360);
        var d1 = PlanarGeometry.PositiveRemainder(Math.Max(end, arc.StartAngleRadians) * DegreesPerRadian, 360);
        if (!AreArcDegreesCertified(arc, d0, d1))
            throw location.Refuse("The arc degree endpoints exceed the angular rounding budget.");
        var a = Encode(d0, writer.Dimensionless) ?? throw location.Refuse("The arc angle cannot be encoded.");
        var b = Encode(d1, writer.Dimensionless) ?? throw location.Refuse("The arc angle cannot be encoded.");
        if (PlanarGeometry.PositiveRemainder(a, 360) == PlanarGeometry.PositiveRemainder(b, 360))
            throw location.Refuse("The arc endpoints collapse at writer precision.");
        return new PlanarPathShape.Arc(support, d0, d1);
    }

    private static bool AreArcDegreesCertified(ProfileArc arc, double d0, double d1)
    {
        try
        {
            // Use a split enclosure of pi. The budget depends on one canonical turn.
            var pi = new Scalar(Math.PI, 1.2246467991473532e-16, 2.465190328815662e-32);
            var scale = Scalar.Exact(180) / pi;
            var budget = Math.BitIncrement(Math.BitIncrement(Math.BitIncrement(CertifiedGeometry.Gamma(2)) * 360) +
                (Math.BitIncrement(360) - 360) * .5);
            var start = Scalar.Exact(arc.StartAngleRadians);
            var end = start + Scalar.Exact(arc.SweepRadians);
            var rounded = arc.StartAngleRadians + arc.SweepRadians;
            if (!(arc.SweepRadians > 0 ? Fits(start, arc.StartAngleRadians, d0) && Fits(end, rounded, d1)
                                       : Fits(end, rounded, d0) && Fits(start, arc.StartAngleRadians, d1)))
                return false;
            var span = Scalar.Exact(d1) - Scalar.Exact(d0);
            if (d1 < d0)
                span += Scalar.Exact(360);
            return (Scalar.Exact(Math.Abs(arc.SweepRadians)) * scale - span).Fits(Math.BitIncrement(budget + budget));

            bool Fits(Scalar angle, double predicted, double degrees)
            {
                var turns = Math.Round((predicted * DegreesPerRadian - degrees) / 360, MidpointRounding.AwayFromZero);
                return (angle * scale - Scalar.Exact(turns) * Scalar.Exact(360) - Scalar.Exact(degrees)).Fits(budget);
            }
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static PlanarPathShape.Spline ExactSpline(ImmutableArray<Point2d> controls, ImmutableArray<double> weights,
        PieceLocation location, PlanarPathEncoding writer)
    {
        var first = controls[0];
        var encodedFirst = EncodedPoint(first, writer) ?? throw location.Refuse("The spline control cannot be encoded.");
        var allEqual = true;
        foreach (var p in controls)
            allEqual &= (EncodedPoint(p, writer) ?? throw location.Refuse("The spline control cannot be encoded.")) == encodedFirst;
        if (allEqual && controls.Any(p => p != first))
            throw location.Refuse("The spline controls collapse at writer precision.");
        return new(controls.Length - 1, [.. BernsteinPolynomial.UnitKnots(controls.Length)], controls, weights);
    }

    private static bool EllipseFits(ProfileEllipseArc e, PlanarPathEncoding writer)
    {
        var (center, major, ratio) = e.Ellipse;
        if (!(ratio >= writer.MinimumEllipseRatio && ratio <= 1 && double.IsFinite(ratio)) || major == default ||
            EncodedPoint(center, writer) is null || EncodedPoint(new(major.X, major.Y), writer) is not { } m || m == default ||
            Encode(e.StartAngleRadians, writer.Dimensionless) is not { } a ||
            Encode(e.EndAngleRadians, writer.Dimensionless) is not { } b || a == b)
            return false;
        var x = Math.Abs(major.X) + Math.Abs(major.Y * ratio);
        var y = Math.Abs(major.Y) + Math.Abs(major.X * ratio);
        return Finite(new(center.X - x, center.Y - y)) && Finite(new(center.X + x, center.Y + y));
    }

    private static double Wrap(double angle, double snap)
    {
        var remainder = PlanarGeometry.PositiveRemainder(angle, Math.Tau);
        return remainder > Math.Tau - snap ? 0 : remainder;
    }

    private static double? Encode(double value, Func<double, double?> callback) =>
        callback(value) is { } decoded && double.IsFinite(decoded) ? decoded : null;

    private static Point2d? EncodedPoint(Point2d point, PlanarPathEncoding writer) =>
        Encode(point.X, writer.Length) is { } x && Encode(point.Y, writer.Length) is { } y ? new(x, y) : null;

    private static void RequireEncodedPositive(double value, Func<double, double?> callback, PieceLocation piece, string name)
    {
        if (Encode(value, callback) is not > 0)
            throw piece.Refuse($"The {name} is not positive at writer precision.");
    }

    private static bool Finite(Point2d point) => double.IsFinite(point.X) && double.IsFinite(point.Y);
    private static Vector2d Divide(Vector2d v, double divisor) => new(v.X / divisor, v.Y / divisor);

    private readonly record struct PieceLocation(int Index, int Count)
    {
        internal PlanarPathExportException Refuse(string message) => new(message, Index, Count);
    }
}
