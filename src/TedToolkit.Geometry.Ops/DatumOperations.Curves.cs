// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the curve and edge queries in solidcore-ops/src/datum.rs and the curve interval in solidcore/src/eval/label.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>A portable curve and the increasing limits of the range used in a datum query.</summary>
/// <param name="Curve">The spatial curve in its recorded parameterization.</param>
/// <param name="Start">The start parameter.</param>
/// <param name="End">The end parameter.</param>
public readonly record struct DatumCurveRecordSpan(CurveRecord Curve, double Start, double End);

public static partial class DatumOperations
{
    /// <summary>Reads an exact oriented circle from a spatial curve record.</summary>
    /// <exception cref="DatumConstructionException">The curve record supplies no circle definition.</exception>
    public static Circle3d GetCurveCircle(CurveRecord curve) => DatumCurveQueries.GetCircle(CurveConverter.ToKernel(curve));

    /// <summary>Gets the straight support of the selected edge using its authored curve label when present.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The edge index is outside the record.</exception>
    /// <exception cref="DatumConstructionException">The curve has no straight support or its direction is undefined.</exception>
    public static Line3d GetEdgeLine(BrepRecord record, BrepEdgeId edge)
    {
        var value = ReadEdge(record, edge);
        try
        {
            return DatumCurveQueries.GetLine(CurveConverter.ToKernel(value.CurveLabel ?? value.Curve));
        }
        catch (DatumConstructionException error) when (error.Reason == DatumFailure.NotStraight)
        {
            throw new DatumConstructionException(error.Reason, error.Message, inner: error, edge: edge);
        }
    }

    /// <summary>Gets the circle of the selected edge from its authored curve label when present.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The edge index is outside the record.</exception>
    /// <exception cref="DatumConstructionException">The edge supplies no exact circle definition.</exception>
    public static Circle3d GetEdgeCircle(BrepRecord record, BrepEdgeId edge)
    {
        var value = ReadEdge(record, edge);
        try
        {
            return GetCurveCircle(value.CurveLabel ?? value.Curve);
        }
        catch (DatumConstructionException error) when (error.Reason == DatumFailure.NotCircular)
        {
            throw new DatumConstructionException(error.Reason, error.Message, inner: error, edge: edge);
        }
    }

    /// <summary>Locates a fraction of the arc length of a spatial curve over the supplied parameter range.</summary>
    /// <exception cref="ArgumentException">The curve record, interval, or fraction is invalid.</exception>
    /// <exception cref="DatumConstructionException">The requested location cannot be certified.</exception>
    public static CurveDatumLocation GetPointAlongCurve(DatumCurveRecordSpan span, double fraction,
        CancellationToken cancellationToken = default) =>
        DatumCurveQueries.GetPointAtFraction(ToKernelSpan(span), fraction, cancellationToken: cancellationToken);

    /// <summary>Locates a fraction of the total arc length of a head-to-tail chain of spatial curves.</summary>
    /// <exception cref="ArgumentException">The chain, a curve record, or the supplied fraction is invalid.</exception>
    /// <exception cref="DatumConstructionException">The requested location cannot be certified.</exception>
    public static CurveDatumLocation GetPointAlongChain(ReadOnlySpan<DatumCurveRecordSpan> spans, double fraction,
        CancellationToken cancellationToken = default)
    {
        var converted = new DatumCurveSpan[spans.Length];
        for (var index = 0; index < spans.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            converted[index] = ToKernelSpan(spans[index]);
        }
        return DatumCurveQueries.GetPointAtFraction(converted, fraction, cancellationToken: cancellationToken);
    }

    /// <summary>Locates a fraction of an edge's arc length in its intrinsic direction.</summary>
    /// <remarks>For a separately modeled circle or ellipse, the form's endpoints determine the forward angular range of the label.</remarks>
    /// <exception cref="ArgumentException">The edge data or fraction is invalid.</exception>
    /// <exception cref="DatumConstructionException">The requested location cannot be certified.</exception>
    public static CurveDatumLocation GetPointAlongEdge(BrepRecord record, BrepEdgeId edge, double fraction,
        CancellationToken cancellationToken = default)
    {
        var value = ReadEdge(record, edge);
        var label = CurveConverter.ToKernel(value.CurveLabel ?? value.Curve);
        var (start, end) = value.CurveLabel is not null ? label switch
        {
            Circle3d circle => ReadAngularRange(value, circle.Frame, circle.Radius, circle.Radius),
            Ellipse3d ellipse => ReadAngularRange(value, ellipse.Frame, ellipse.XRadius, ellipse.YRadius),
            _ => (value.Start, value.End),
        } : (value.Start, value.End);
        return DatumCurveQueries.GetPointAtFraction(new DatumCurveSpan(label, start, end), fraction,
            cancellationToken: cancellationToken);
    }

    private static DatumCurveSpan ToKernelSpan(DatumCurveRecordSpan span) =>
        new(CurveConverter.ToKernel(span.Curve), span.Start, span.End);

    private static EdgeRecord ReadEdge(BrepRecord record, BrepEdgeId edge)
    {
        ArgumentNullException.ThrowIfNull(record);
        if (edge.Index < 0 || edge.Index >= record.Edges.Length)
            throw new ArgumentOutOfRangeException(nameof(edge));
        return record.Edges[edge.Index];
    }

    private static (double Start, double End) ReadAngularRange(EdgeRecord edge, Frame3d frame, double xRadius, double yRadius)
    {
        var form = CurveConverter.ToKernel(edge.Curve);
        if (!(double.IsFinite(edge.Start) && double.IsFinite(edge.End) && edge.Start < edge.End && xRadius > 0 && yRadius > 0))
            throw new ArgumentException("The conic edge needs a finite increasing range and positive radii.", nameof(edge));
        var start = Angle(edge.Start);
        var end = Angle(edge.End);
        var sweep = ForwardAngle(end - start);
        return (start, start + (sweep <= 1e-12 ? Math.Tau : sweep));

        double Angle(double parameter)
        {
            var point = CurveParameterEvaluation.ReadFirst(form, parameter).Position;
            var local = frame.DropToPlane(point);
            return ForwardAngle(Math.Atan2(local.Y / yRadius, local.X / xRadius));
        }
    }

    private static double ForwardAngle(double angle)
    {
        var remainder = angle % Math.Tau;
        return remainder < 0 ? remainder + Math.Tau : remainder;
    }
}
