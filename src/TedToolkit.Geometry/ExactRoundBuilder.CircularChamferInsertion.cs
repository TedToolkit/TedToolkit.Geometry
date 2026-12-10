// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's linear section of torus_fillet_geom_parts and the closed-edge insertion.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    /// <summary>Inserts a chamfer defined by dimensions around a closed circular edge of a solid.</summary>
    /// <param name="body">The source solid.</param>
    /// <param name="edge">A closed circular edge between two coaxial supports.</param>
    /// <param name="firstSupport">The face used as the reference for the first dimension and, on a two-rail chamfer, the V = 0 rail.</param>
    /// <param name="size">The pair of setbacks, distance and angle, or chord length.</param>
    /// <param name="chamfered">The new solid with the adjacent faces trimmed to the rails on success.</param>
    /// <param name="chamferFace">The inserted face ID in the new solid.</param>
    /// <param name="tolerance">The positive finite model-space bound for the form and adjoining trims.</param>
    /// <returns>True when both rails and the revolved section fit in the source boundary.</returns>
    /// <remarks>The rails must stay within planar faces or follow full isocurves on the coaxial supports.
    /// A complete exterior cylindrical rim can consume its disk cap when the equal setbacks reach the axis exactly.
    /// Its conical replacement keeps the cylinder's U clock and proceeds along V from the wall rail to the singular apex.
    /// Equal setbacks short of the axis can retain the exterior disk with an exact cone when the procedural insertion cannot trim both sides.
    /// The procedural two-rail chamfer retains its requested dimensions for evaluation and exchange.</remarks>
    /// <exception cref="ArgumentNullException">The solid or the size is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An edge or face ID or the tolerance is invalid.</exception>
    public static bool TryInsertCircularChamfer(Brep body, BrepEdgeId edge, BrepFaceId firstSupport, ChamferSize size,
        [NotNullWhen(true)] out Brep? chamfered, out BrepFaceId chamferFace, double tolerance = 1e-6)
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
        var source = body.GetEdge(edge);
        if (!body.IsManifoldSolid || source.StartVertex is not { } vertex || source.EndVertex != vertex)
            return false;
        try
        {
            if (!body.TryPrepareChamfer(edge, firstSupport, size, out var prepared) || prepared.Definition is not { } definition ||
                body.TryFindCircularChamferOffsetFold(prepared, out _))
                return false;
            if (TryChamferCylinderCapToApex(body, prepared, tolerance, out chamfered, out chamferFace))
                return true;
            if (body.TryChamferConsumedThroughBore(prepared, tolerance, out chamferFace) is { } consumed)
            {
                chamfered = consumed;
                return true;
            }
            if (TryInsertCircularChamferOnTwoRails(body, edge, firstSupport, vertex, prepared, definition, tolerance, out chamfered))
            {
                chamferFace = new(body.Faces.Length);
                return true;
            }
            return TryChamferCylinderWithRetainedCap(body, prepared, tolerance, out chamfered, out chamferFace);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryInsertCircularChamferOnTwoRails(Brep body, BrepEdgeId edge, BrepFaceId firstSupport, BrepVertexId vertex,
        BrepChamferPreparation prepared, ExactChamfer definition, double tolerance, [NotNullWhen(true)] out Brep? chamfered)
    {
        chamfered = null;
        try
        {
            var source = body.GetEdge(edge);
            var uses = body.GetRadialEdgeUses(edge);
            var forward = uses[0].Face == firstSupport;
            var (a, b) = (prepared.FirstNormalOffset, prepared.SecondNormalOffset);
            var contactTolerance = Math.Max(double.Epsilon, Math.Min(tolerance / 16, 1e-9));
            if (!body.TryTraceEdgeOffsetSpine(edge, forward ? a : b, forward ? b : a, out var spine, contactTolerance) ||
                !spine.IsClosed || !spine.TryEvaluate(source.Interval.Midpoint, out var contact) ||
                !spine.TryCreateCoaxialChamferSheet(definition, forward, tolerance, out var frame, out var sheet))
                return false;
            var first = ReadInsertionRail(body, uses[forward ? 0 : 1], vertex);
            var second = ReadInsertionRail(body, uses[forward ? 1 : 0], vertex);
            if (!TryTrimInsertionSide(body, first, sheet.Edges[0], forward ? contact.FirstParameters : contact.SecondParameters,
                    tolerance, false, out var firstEdit) ||
                !TryTrimInsertionSide(body, second, sheet.Edges[1], forward ? contact.SecondParameters : contact.FirstParameters,
                    tolerance, false, out var secondEdit) ||
                !HasRingInsertionClearance(body, first.Face, second.Face, sheet.Faces[0].Surface, frame, tolerance) ||
                !TryFinishRingInsertion(body, first, second, firstEdit, secondEdit, sheet, out chamfered))
                return false;
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }
    }
}
