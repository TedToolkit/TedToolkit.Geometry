// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the named support dimensions in SolidCore's chamfer_sides operation.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    /// <summary>Chamfers one straight edge of a rectangular box using setbacks on the named and opposite supports.</summary>
    /// <param name="body">The source solid.</param>
    /// <param name="edge">The open edge between the two planar supports.</param>
    /// <param name="firstSupport">The incident face that receives the first setback.</param>
    /// <param name="size">The two positive setbacks from <see cref="ChamferSize.FromSetbacks"/>,
    /// measured from the edge along their supports.</param>
    /// <param name="chamfered">The new solid on success.</param>
    /// <param name="chamferFace">The inserted planar bevel face ID on success.</param>
    /// <param name="tolerance">The positive finite model-space distance used to prove the cuts and trim lifts.</param>
    /// <returns>True when both rails and both end cuts fit the rectangular stock and the result passes full validation.</returns>
    /// <exception cref="ArgumentNullException">The body or size is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID, face ID, or tolerance is invalid.</exception>
    public static bool TryInsertOpenChamfer(Brep body, BrepEdgeId edge, BrepFaceId firstSupport, ChamferSize size,
        [NotNullWhen(true)] out Brep? chamfered, out BrepFaceId chamferFace, double tolerance = 1e-8)
    {
        ArgumentNullException.ThrowIfNull(body);
        ArgumentNullException.ThrowIfNull(size);
        if ((uint)edge.Index >= (uint)body.Edges.Length)
            throw new ArgumentOutOfRangeException(nameof(edge));
        if ((uint)firstSupport.Index >= (uint)body.Faces.Length)
            throw new ArgumentOutOfRangeException(nameof(firstSupport));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        chamfered = null;
        chamferFace = default;

        try
        {
            if (!HasRectangularChamferTopology(body, edge, tolerance) ||
                body.Edges.ToArray().Any(item => item is not { Curve: LineSegment3d, CurveLabel: null, MassAttribute: null,
                    IsNativeBareLine: null, RayTraversalIsReversed: false } || item.Interval != new ParameterInterval(0, 1)) ||
                body.Vertices.ToArray().Any(vertex => vertex.MassAttribute is not null) ||
                body.Faces.ToArray().Any(face => face is not { Plane: not null, SurfaceLabel: null, ProceduralBlend: null,
                    ProceduralSweep: null, DraftedSurface: null, NativeScrewProvenance: null }) ||
                !body.CheckBrep(BrepValidationLevel.Full).IsValid ||
                !body.TryPrepareChamfer(edge, firstSupport, size, out var preparation) ||
                preparation.Definition is not SetbackChamfer dimensions ||
                !(dimensions.FirstDistance > tolerance && dimensions.SecondDistance > tolerance))
                return false;

            var named = new NamedStraightChamfer(firstSupport, dimensions.FirstDistance, dimensions.SecondDistance);
            if (!TryInsertOpenBlendCore(body, edge, dimensions.FirstDistance, chamfer: true, out var candidate, tolerance,
                    certifyPlanarSelection: false, out _, default, named) ||
                !candidate.CheckBrep(BrepValidationLevel.Full).IsValid || candidate.GetMaterialCensus() != (1, 0))
                return false;
            for (var i = 0; i < candidate.Edges.Length; i++)
            {
                var changed = candidate.Edges[i];
                if (i < body.Edges.Length && ReferenceEquals(changed.Curve, body.Edges[i].Curve))
                    continue;
                var limit = body.Tolerance > 0 ? Math.Min(tolerance, body.Tolerance) : tolerance;
                if (changed.Tolerance > 0)
                    limit = Math.Min(limit, changed.Tolerance);
                foreach (var use in candidate.GetRadialEdgeUses(new(i)))
                {
                    var zone = candidate.GetFace(use.Face).Tolerance;
                    if (zone > 0)
                        limit = Math.Min(limit, zone);
                }
                if (!candidate.TryBoundEdgeTrimGap(new(i), limit, out _))
                    return false;
            }

            chamfered = candidate;
            chamferFace = new(body.Faces.Length);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }
    }

    private readonly record struct NamedStraightChamfer(BrepFaceId FirstSupport, double FirstSetback, double SecondSetback);
}
