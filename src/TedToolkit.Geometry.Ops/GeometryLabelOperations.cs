// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/label.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class SurfaceOperations
{
    /// <summary>Gets the natural parameter ranges of a portable definition in its label coordinates.</summary>
    /// <param name="surface">The validated surface definition.</param>
    /// <returns>U and V ranges, or null when the definition has no readable natural chart.</returns>
    /// <exception cref="ArgumentNullException">The definition is null.</exception>
    public static (NaturalParameterRange U, NaturalParameterRange V)? GetNaturalDomain(SurfaceRecord surface)
    {
        ArgumentNullException.ThrowIfNull(surface);
        try
        {
            return surface switch
            {
                BallPatchSurfaceRecord or ConeSurfaceRecord or TorusSurfaceRecord =>
                    GeometryLabelQueries.GetSurfaceDomain(BrepConverter.ToFaceLabel(surface)),
                _ => GeometryLabelQueries.GetSurfaceDomain(SurfaceConverter.ToKernel(surface)),
            };
        }
        catch (Exception exception) when (exception is ArgumentException or NotSupportedException or ArithmeticException)
        {
            return null;
        }
    }
}

public static partial class CurveOperations
{
    /// <summary>Reads an interval in the parameter units of a curve label.</summary>
    /// <param name="label">The portable curve label.</param>
    /// <param name="form">An optional form which supplies the modeled parameterization.</param>
    /// <param name="interval">The edge's increasing interval in its modeled parameterization.</param>
    /// <returns>The interval in label coordinates, or null when the required geometry cannot be read or evaluated.</returns>
    /// <exception cref="ArgumentNullException">The label is null.</exception>
    public static ParameterInterval? GetLabelInterval(CurveRecord label, CurveRecord? form, ParameterInterval interval)
    {
        ArgumentNullException.ThrowIfNull(label);
        if (form is null || label is not (CircleRecord or EllipseRecord))
            return interval;
        try
        {
            return GeometryLabelQueries.GetCurveInterval(CurveConverter.ToKernel(label), CurveConverter.ToKernel(form), interval);
        }
        catch (Exception exception) when (exception is ArgumentException or NotSupportedException or ArithmeticException)
        {
            return null;
        }
    }
}

public static partial class BrepOperations
{
    /// <summary>Gets a portable edge's interval in its curve label's parameterization.</summary>
    /// <param name="edge">The edge with its modeled interval and optional analytic label.</param>
    /// <returns>The interval, or null when a required endpoint cannot be recovered.</returns>
    /// <exception cref="ArgumentNullException">The edge is null.</exception>
    public static ParameterInterval? GetEdgeLabelInterval(EdgeRecord edge)
    {
        ArgumentNullException.ThrowIfNull(edge);
        var interval = new ParameterInterval(edge.Start, edge.End);
        return edge.CurveLabel is { } label ? CurveOperations.GetLabelInterval(label, edge.Curve, interval) : interval;
    }

    /// <summary>Reports whether the stored face form's normal opposes the outward normal of its surface label.</summary>
    /// <param name="face">The portable face definition and its modeled parameter rectangle.</param>
    /// <returns>False for a face in its own chart or a procedural blend. Null denotes an unavailable comparison.</returns>
    /// <remarks>This compares the underlying charts at the rectangle midpoint, independent of shell or trim orientation.</remarks>
    /// <exception cref="ArgumentNullException">The face is null.</exception>
    public static bool? GetFaceFormTurn(FaceRecord face)
    {
        ArgumentNullException.ThrowIfNull(face);
        if (face.Surface is not { } spline || face.SurfaceLabel is not { } label ||
            face.ProceduralBlend is not null || label is ExactRoundSurfaceRecord or ProceduralBlendDefinitionRecord)
            return false;
        try
        {
            var form = (BSplineSurface)SurfaceConverter.ToKernel(spline);
            var domain = face.ModeledDomain is { } rectangle
                ? new Bounds2d(rectangle.UStart, rectangle.VStart, rectangle.UEnd, rectangle.VEnd)
                : new Bounds2d(form.DomainU.Start, form.DomainV.Start, form.DomainU.End, form.DomainV.End);
            return label is ToroidalSurfaceRecord
                ? GeometryLabelQueries.GetFormTurn(SurfaceConverter.ToKernel(label), form, domain)
                : GeometryLabelQueries.GetFormTurn(BrepConverter.ToFaceLabel(label), form, domain);
        }
        catch (Exception exception) when (exception is ArgumentException or NotSupportedException or ArithmeticException)
        {
            return null;
        }
    }
}
