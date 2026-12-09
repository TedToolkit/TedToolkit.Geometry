// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/geometry_write.rs and the curve database layouts.

using static TedToolkit.Geometry.Convert.LegacyGeometryFormat;

namespace TedToolkit.Geometry.Convert;

/// <summary>Writes curve records for a legacy SolidCore geometry database.</summary>
public static partial class LegacyCurveWriter
{
    /// <summary>Writes one curve with its object type and dimension header.</summary>
    /// <param name="curve">The immutable kernel curve to encode.</param>
    /// <param name="version">The database version of the enclosing format.</param>
    /// <param name="encoding">The requested ASCII or binary representation.</param>
    /// <returns>The complete curve record, including its nested definitions.</returns>
    /// <remarks>
    /// Supports lines, conics, splines, polylines, cubic Hermite curves, offsets, projections, composites and spline surface associations.
    /// ASCII retains round-trip precision. Materialized spline representations preserve the active parameters.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The encoding or nesting is invalid.</exception>
    /// <exception cref="NotSupportedException">The curve representation or projection is unavailable in the target version.</exception>
    /// <exception cref="ArithmeticException">A coordinate cannot be represented in the database format.</exception>
    public static byte[] Write(ICurve3d curve, ulong version, LegacyDatabaseEncoding encoding)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (!Enum.IsDefined(encoding))
            throw new ArgumentOutOfRangeException(nameof(encoding));
        var writer = new LegacyDatabaseWriter(encoding);
        WriteCurve(writer, curve, version, depth: 0,
            nativeBooleanOrder: curve is LegacyConicCurve or Circle3d or Ellipse3d or CircularArc3d or EllipticalArc3d);
        return writer.ToArray();
    }

    internal static void WriteCurve(LegacyDatabaseWriter writer, ICurve3d curve, ulong version, int depth,
        bool nativeBooleanOrder = false, (long KnotType, long Form)? splineMetadata = null)
    {
        if (depth >= MaximumNesting)
            throw new ArgumentOutOfRangeException(nameof(curve), "The legacy curve nesting limit was exceeded.");
        switch (curve)
        {
            case LineSegment3d segment:
                WriteLine(writer, new Line3d(segment.Start, segment.End.OffsetFrom(segment.Start)), new(0, 1), version);
                break;
            case Line3d line:
                WriteLine(writer, line, ParameterInterval.Unbounded, version);
                break;
            case LegacyGeneratorLine line:
                writer.WriteCurveHeader(LineType, line.Dimension);
                writer.Vector(line.Origin.OffsetFrom(default));
                writer.Vector(line.Axis);
                writer.Reals([line.StepDomain.Min, line.StepDomain.Max]);
                writer.Reals([line.Scale]);
                writer.FlagField(line.IsSplineReversed, nativeBooleanOrder);
                WriteStoredSpline(writer, line.Spline, version, (short)line.Dimension, form: 0);
                break;
            case LegacyConicCurve conic:
                WriteConic(writer, conic, version, nativeBooleanOrder);
                break;
            case Circle3d or Ellipse3d or CircularArc3d or EllipticalArc3d or Parabola3d or Hyperbola3d:
                WriteConic(writer, CreateConic(curve), version, nativeBooleanOrder);
                break;
            case BSplineCurve spline:
                writer.WriteCurveHeader(SplineType, 3);
                WriteSpline(writer, spline, version, form: splineMetadata?.Form ?? 6, knotType: splineMetadata?.KnotType ?? 1);
                break;
            case HomogeneousBSplineCurve spline:
                writer.WriteCurveHeader(SplineType, 3);
                WriteHomogeneous(writer, spline, version, dimension: 3, rational: true,
                    form: splineMetadata?.Form ?? 6, knotType: splineMetadata?.KnotType ?? 1);
                break;
            case BSplineCurve2d spline:
                writer.WriteCurveHeader(SplineType, 2);
                WriteHomogeneous(writer, spline.EmbeddedCurve, version, dimension: 2, rational: false);
                break;
            case HomogeneousBSplineCurve2d spline:
                writer.WriteCurveHeader(SplineType, 2);
                WriteHomogeneous(writer, spline.EmbeddedCurve, version, dimension: 2, rational: true);
                break;
            case Polyline3d polyline:
                writer.WriteCurveHeader(SplineType, 3);
                WriteSpline(writer, polyline.ToBSplineCurve(), version, form: 0);
                break;
            case HermiteCurve3d hermite:
                WriteHermite(writer, hermite);
                break;
            case OffsetCurve3d offset:
                WriteOffset(writer, offset, version, depth);
                break;
            case ProjectedCurve3d projected:
                WriteProjected(writer, projected, version, depth);
                break;
            case CompositeCurve3d composite:
                WriteComposite(writer, composite, version, depth);
                break;
            case CurveOnSurface trace:
                WriteCurveOnSurface(writer, trace, version, depth);
                break;
            case SurfaceTangentField3d field:
                writer.WriteCurveHeader(TangentFieldType, 3);
                writer.UnsignedLongField(field.DirectionTypeCode);
                writer.Vector(field.StartTangent);
                writer.Vector(field.EndTangent);
                WriteCurveOnSurfaceBody(writer, field.Trace, version, depth);
                break;
            case SurfaceIsoCurve3d iso:
                WriteIsoCurve(writer, iso, version, depth);
                break;
            case MappedParameterCurve3d mapped:
                WriteCurve(writer, Remap(mapped.Source, mapped.Map.Source, mapped.Map.Target, mapped.Map.Reversed, depth + 1),
                    version, depth);
                break;
            default:
                throw new NotSupportedException($"The legacy database cannot represent {curve.GetType().Name}.");
        }
    }

    private static void WriteStoredSpline(LegacyDatabaseWriter writer, ICurve3d curve, ulong version, short dimension, long form)
    {
        if (curve is BSplineCurve spline)
            WriteHomogeneous(writer, spline.ToHomogeneousCurve(), version, dimension, !spline.Weights.IsEmpty, form);
        else
            WriteHomogeneous(writer, (HomogeneousBSplineCurve)curve, version, dimension, rational: true, form);
    }

    private static void WriteSpline(LegacyDatabaseWriter writer, BSplineCurve curve, ulong version, long form = 6, long knotType = 1)
    {
        if (!curve.Weights.IsEmpty)
        {
            WriteHomogeneous(writer, curve.ToHomogeneousCurve(), version, dimension: 3, rational: true, form, knotType);
            return;
        }
        WriteSplineHeader(writer, curve.Degree, curve.ControlPoints.Length, version, dimension: 3, rational: false, form, knotType);
        writer.CartesianControls(curve.ControlPoints);
        writer.Knots(curve.Knots);
    }

    private static void WriteHomogeneous(LegacyDatabaseWriter writer, HomogeneousBSplineCurve curve, ulong version,
        short dimension, bool rational, long form = 6, long knotType = 1)
    {
        WriteSplineHeader(writer, curve.Degree, curve.ControlPoints.Length, version, dimension, rational, form, knotType);
        writer.HomogeneousControls(curve.ControlPoints, dimension, rational);
        writer.Knots(curve.Knots);
    }

    private static void WriteSplineHeader(LegacyDatabaseWriter writer, int degree, int controls, ulong version,
        short dimension, bool rational, long form, long knotType = 1)
    {
        if (degree is < 1 or > MaximumSplineDegree)
            throw new NotSupportedException("The curve degree is outside the legacy database limit.");
        writer.LongField(controls - 1);
        writer.ShortField((short)degree);
        writer.ShortField(rational ? (short)1 : (short)0);
        writer.ShortField(dimension);
        if (version > 32)
        {
            writer.LongField(knotType);
            writer.LongField(form);
        }
    }

    internal static void WriteParameterBoundary(LegacyDatabaseWriter writer, ICurve2d curve, ulong version, int depth)
    {
        if (depth >= MaximumNesting)
            throw new ArgumentOutOfRangeException(nameof(curve), "The legacy curve nesting limit was exceeded.");
        switch (curve)
        {
            case BSplineCurve2d spline:
                WriteCurve(writer, spline, version, depth);
                break;
            case HomogeneousBSplineCurve2d spline:
                WriteCurve(writer, spline, version, depth);
                break;
            case LegacyParameterBoundary { Dimension: 3 } bound:
                WriteCurve(writer, bound.Source, version, depth);
                break;
            case LegacyParameterBoundary { Source: BSplineCurve spline }:
                writer.WriteCurveHeader(SplineType, 2);
                WriteHomogeneous(writer, spline.ToHomogeneousCurve(), version, dimension: 2, rational: !spline.Weights.IsEmpty);
                break;
            case LegacyParameterBoundary { Source: HomogeneousBSplineCurve spline }:
                writer.WriteCurveHeader(SplineType, 2);
                WriteHomogeneous(writer, spline, version, dimension: 2, rational: true);
                break;
            case LegacyParameterBoundary { Source: LineSegment3d line }:
                WriteLine(writer, new(line.Start, line.End.OffsetFrom(line.Start)), new(0, 1), version, dimension: 2);
                break;
            case LegacyParameterBoundary { Source: Line3d line }:
                WriteLine(writer, line, ParameterInterval.Unbounded, version, dimension: 2);
                break;
            case LegacyParameterBoundary { Source: LegacyConicCurve conic }:
                WriteConic(writer, conic, version);
                break;
            default:
                throw new NotSupportedException($"The legacy database cannot encode the UV boundary {curve.GetType().Name}.");
        }
    }

    private static void WriteLine(LegacyDatabaseWriter writer, Line3d line, ParameterInterval domain, ulong version, short dimension = 3)
    {
        if (!line.Origin.IsFinite || !line.Direction.IsFinite)
            throw new ArithmeticException("A legacy line requires finite coordinates.");
        if (!line.Direction.TryGetLengthAndDirection(out var length, out var axis))
            axis = new(1, 0, 0);
        var start = line.Evaluate(domain.Min);
        var end = line.Evaluate(domain.Max);
        if (!start.IsFinite || !end.IsFinite || !double.IsFinite(length))
            throw new ArithmeticException("The encoded line and its endpoints exceed the finite range.");
        writer.WriteCurveHeader(LineType, dimension);
        writer.Vector(line.Origin.OffsetFrom(default));
        writer.Vector(axis);
        writer.Reals([domain.Min, domain.Max]);
        writer.Reals([length]);
        writer.FlagField(false);
        WriteSplineHeader(writer, 1, 2, version, dimension, rational: false, form: 0);
        if (dimension == 2)
        {
            writer.Reals([start.X, start.Y]);
            writer.Reals([end.X, end.Y]);
        }
        else
        {
            writer.Vector(start.OffsetFrom(default));
            writer.Vector(end.OffsetFrom(default));
        }
        writer.Knots([domain.Min, domain.Min, domain.Max, domain.Max]);
    }

    private static void WriteHermite(LegacyDatabaseWriter writer, HermiteCurve3d curve)
    {
        var start = ScaledVector3d.From(curve.Start.OffsetFrom(default));
        var end = ScaledVector3d.From(curve.End.OffsetFrom(default));
        var first = ScaledVector3d.From(curve.StartDerivative);
        var last = ScaledVector3d.From(curve.EndDerivative);
        var two = ScaledNumber.From(2);
        var chord = end.Subtract(start);
        var quadratic = chord.Scale(ScaledNumber.From(3)).Subtract(first.Scale(two)).Subtract(last);
        var cubic = first.Add(last).Subtract(chord.Scale(two));
        writer.WriteCurveHeader(HermiteType, 3);
        writer.Vector(curve.Start.OffsetFrom(default));
        writer.Vector(curve.StartDerivative);
        writer.Vector(curve.End.OffsetFrom(default));
        writer.Vector(curve.EndDerivative);
        writer.Vector(quadratic.ToVector());
        writer.Vector(cubic.ToVector());
    }

    private static void WriteOffset(LegacyDatabaseWriter writer, OffsetCurve3d offset, ulong version, int depth)
    {
        writer.WriteCurveHeader(OffsetType, 3);
        writer.Vector(offset.Normal);
        writer.Reals([offset.Distance]);
        writer.Reals([offset.DomainStart, offset.DomainEnd]);
        writer.FlagField(offset.IsReversed);
        writer.Text(" OffsetCurve->BaseCurve\n"u8);
        // A native reversed offset reflects about its stored interval. A managed trim retains the original reflection.
        var source = offset.SourceInterval == offset.Domain
            ? offset.SourceCurve : Remap(offset.SourceCurve, offset.SourceInterval, offset.Domain, reversed: false, depth + 1);
        WriteCurve(writer, source, version, depth + 1);
    }

    private static void WriteProjected(LegacyDatabaseWriter writer, ProjectedCurve3d curve, ulong version, int depth)
    {
        var projection = curve.Projection;
        var type = projection.Kind switch
        {
            PlaneProjection3d.ProjectionKind.Parallel or PlaneProjection3d.ProjectionKind.StoredParallel => 0,
            PlaneProjection3d.ProjectionKind.Perspective => 1,
            PlaneProjection3d.ProjectionKind.Rotation => 2,
            _ => throw new NotSupportedException("The projection mode has no legacy database code."),
        };
        if (version <= 34 && type != 0 && projection.Auxiliary != new Vector3d(Undefined, Undefined, Undefined))
            throw new NotSupportedException("The target database version has no auxiliary projection field.");
        writer.WriteCurveHeader(ProjectedType, 3);
        writer.Vector(projection.Origin.OffsetFrom(default));
        writer.Vector(projection.Axis);
        if (version > 34)
            writer.Vector(projection.Auxiliary);
        writer.LongField(type);
        writer.Text(" ProjectedCurve->ProjectedCurve\n"u8);
        WriteCurve(writer, curve.SourceCurve, version, depth + 1);
    }

    private static void WriteComposite(LegacyDatabaseWriter writer, CompositeCurve3d curve, ulong version, int depth)
    {
        writer.WriteCurveHeader(CompositeType, 3);
        writer.LongField(curve.Segments.Length);
        writer.FlagField(curve.IsClosed);
        for (var i = 0; i < curve.Segments.Length; i++)
        {
            var segment = curve.Segments[i];
            writer.LongField(2); // C0, the native default when building a composite.
            writer.FlagField(!segment.Reversed);
            writer.Reals([curve.GetGapBefore(i) ?? 0]);
            writer.Reals([segment.GapToNext ?? 0]);
            writer.FlagField(true);
            writer.Text(" SmCompositeCurve->CurveBeingConverted\n"u8);
            WriteCurve(writer, segment.Curve, version, depth + 1);
        }
    }

    private static void WriteCurveOnSurface(LegacyDatabaseWriter writer, CurveOnSurface curve, ulong version, int depth)
    {
        if (!curve.UsesStoredUv)
            foreach (var control in curve.ParameterCurve.ControlPoints)
                if (!curve.SurfaceDomain.Contains(new(control.X, control.Y)))
                    throw new NotSupportedException("The legacy surface trace cannot encode managed UV clipping.");

        writer.WriteCurveHeader(CurveOnSurfaceType, 3);
        WriteCurveOnSurfaceBody(writer, curve, version, depth);
    }

    private static void WriteCurveOnSurfaceBody(LegacyDatabaseWriter writer, CurveOnSurface curve, ulong version, int depth)
    {
        RequireClampedSupport(curve.Surface);
        writer.Domain(curve.SurfaceDomain);
        writer.FlagField(true); // Recompute the native break cache after reading.
        writer.Text(" CrvOnSurf->UVCurve\n"u8);
        if (depth + 1 >= MaximumNesting)
            throw new ArgumentOutOfRangeException(nameof(curve), "The legacy geometry nesting limit was exceeded.");
        writer.WriteCurveHeader(SplineType, 2);
        WriteHomogeneous(writer, curve.ParameterCurve.ToHomogeneousCurve(), version, dimension: 2,
            rational: !curve.ParameterCurve.Weights.IsEmpty);
        writer.Text(" CrvOnSurf->Surface\n"u8);
        LegacySurfaceWriter.WriteSurface(writer, curve.Surface, version, depth + 1);
    }

    private static void WriteIsoCurve(LegacyDatabaseWriter writer, SurfaceIsoCurve3d curve, ulong version, int depth)
    {
        RequireClampedSupport(curve.Surface);
        if (curve.Sweep is not null)
            throw new NotSupportedException("The legacy isocurve cannot encode its retained sweep evaluator.");
        writer.WriteCurveHeader(IsoCurveType, 3);
        writer.LongField(curve.FixedAxis == SurfaceParameterAxis.U ? 0 : 1);
        writer.Reals([curve.FixedParameter]);
        writer.FlagField(curve.FixedSide == SplineKnotSide.Right);
        writer.Text(" IsoCurve->Surface\n"u8);
        LegacySurfaceWriter.WriteSurface(writer, curve.Surface, version, depth + 1);
    }

    private static void RequireClampedSupport(BSplineSurface surface)
    {
        if (!LegacySurfaceEvaluation.HasClampedDomain(surface))
            throw new NotSupportedException("The legacy curve association requires a clamped Cartesian spline support.");
    }

    private static ICurve3d Remap(ICurve3d curve, ParameterInterval source, ParameterInterval target, bool reversed, int depth)
    {
        if (depth >= MaximumNesting)
            throw new ArgumentOutOfRangeException(nameof(curve), "The legacy curve nesting limit was exceeded.");
        switch (curve)
        {
            case Line3d line:
                var start = line.Evaluate(reversed ? source.Max : source.Min);
                var end = line.Evaluate(reversed ? source.Min : source.Max);
                return BSplineCurve.FromControlNet(1, [start, end], [target.Min, target.Min, target.Max, target.Max]);
            case LineSegment3d segment:
                return Remap(segment.ToBSplineCurve(), source, target, reversed, depth);
            case Polyline3d polyline:
                return Remap(polyline.ToBSplineCurve(), source, target, reversed, depth);
            case BSplineCurve2d planar:
                return Remap(planar.EmbeddedCurve, source, target, reversed, depth);
            case HomogeneousBSplineCurve2d planar:
                return Remap(planar.EmbeddedCurve, source, target, reversed, depth);
            case BSplineCurve spline:
                var part = spline.Extract(source);
                return (reversed ? part.Reverse() : part).Reparameterize(target);
            case HomogeneousBSplineCurve spline:
                var homogeneous = spline.Extract(source);
                return (reversed ? homogeneous.Reverse() : homogeneous).Reparameterize(target);
            case HermiteCurve3d hermite:
                return Remap(hermite.ToBSplineCurve(), source, target, reversed, depth);
            case ProjectedCurve3d projected:
                return projected.WithSource(Remap(projected.SourceCurve, source, target, reversed, depth + 1));
            case OffsetCurve3d offset:
                var original = offset.Trim(source);
                var remapped = new OffsetCurve3d(Remap(original.SourceCurve, original.SourceInterval, target, reversed: false, depth + 1),
                    original.Normal, original.Distance, target);
                return reversed != offset.IsReversed ? remapped.Reverse() : remapped;
            case MappedParameterCurve3d mapped:
                var window = new ParameterInterval(mapped.Map.ToSource(source.Min), mapped.Map.ToSource(source.Max));
                return Remap(mapped.Source, window, target, reversed != mapped.Map.Reversed, depth + 1);
            case CompositeCurve3d composite:
                CheckCompositeDepth(composite, depth);
                if (composite.TryToBSplineCurve(out var joined))
                    return Remap(joined, source, target, reversed, depth);
                break;
        }
        throw new NotSupportedException($"The source parameters of {curve.GetType().Name} cannot be written exactly.");
    }

    private static void CheckCompositeDepth(CompositeCurve3d curve, int depth)
    {
        if (depth >= MaximumNesting)
            throw new ArgumentOutOfRangeException(nameof(curve), "The legacy curve nesting limit was exceeded.");
        foreach (var segment in curve.Segments)
            if (segment.Curve is CompositeCurve3d composite)
                CheckCompositeDepth(composite, depth + 1);
    }
}
