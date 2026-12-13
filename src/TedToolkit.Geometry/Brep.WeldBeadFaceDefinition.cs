// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts exact weld face classification in SolidCore's blend/weld_bead.rs. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal Brep? TryLabelDetachedFlatWeldFace(Point3d start, Vector3d sweep, Vector3d firstLeg, Vector3d secondLeg,
        ExactChamfer rails)
    {
        if (!sweep.TryNormalizeDirection(out var direction) ||
            !direction.Cross(firstLeg).TryNormalizeDirection(out var firstNormal) ||
            !direction.Cross(secondLeg).TryNormalizeDirection(out var secondNormal) ||
            !secondLeg.Subtract(firstLeg).Cross(direction).TryNormalizeDirection(out var chordNormal))
            return null;
        var firstToward = firstNormal.Dot(secondLeg);
        var secondToward = secondNormal.Dot(firstLeg);
        if (!(double.IsFinite(firstToward) && double.IsFinite(secondToward)) || firstToward == 0 || secondToward == 0)
            return null;

        try
        {
            var (firstOffset, secondOffset) = rails.GetNormalOffsets();
            firstOffset = Math.CopySign(firstOffset, firstToward);
            secondOffset = Math.CopySign(secondOffset, secondToward);
            var center = start.Along(firstLeg, 1).Along(firstNormal, firstOffset);
            Bounds2d domain = new(0, 0, 1, 1);
            var first = new ExactRoundContact(BlendSupportKind.Plane, new PlanarSurface3d(start, sweep, firstLeg).CreatePatch(domain),
                new(0, 1), firstOffset);
            var second = new ExactRoundContact(BlendSupportKind.Plane, new PlanarSurface3d(start, sweep, secondLeg).CreatePatch(domain),
                new(0, 1), secondOffset);
            var label = new ExactRoundFaceLabel(ExactRoundClass.Chord, first, second, 0, center, Tolerance, false, false, null,
                new(0, 1, SurfaceParameterAxis.U), ExactRoundNetKind.Plane, rails);
            return TryApplyWeldFaceLabel(this, label, chordNormal, out var mapped, allowBilinearChord: true) ? mapped : null;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException)
        {
            // The detached sweep can have a valid boundary even when the supporting chart cannot be certified.
            return null;
        }
    }

    private bool TryLabelWeldBeads(ImmutableArray<Brep> source, LineSegment3d joint, ExactChamfer rails, double sagitta,
        BrepFaceId firstFace, BrepFaceId secondFace, BrepEdgeUseBinormal firstAt, BrepEdgeUseBinormal secondAt,
        Vector3d firstInto, Vector3d secondInto, double firstLeg, double secondLeg, out ImmutableArray<Brep> labelled)
    {
        labelled = [];
        var root = joint.Evaluate(.5);
        var foot1 = root.Along(firstInto, firstLeg);
        var foot2 = root.Along(secondInto, secondLeg);
        var (firstOffset, secondOffset) = rails.GetNormalOffsets();
        var toward = secondInto.Subtract(firstInto.Scale(firstInto.Dot(secondInto)));
        if (!toward.TryUnitize(out var normal))
            return false;
        var center = foot1.Along(normal, firstOffset);
        var first = Contact(firstFace, firstAt.SurfaceParameters, foot1, firstOffset);
        var second = Contact(secondFace, secondAt.SurfaceParameters, foot2, secondOffset);
        var label = new ExactRoundFaceLabel(ExactRoundClass.Chord, first, second, 0, center, Tolerance, false, false, null,
            new(0, 1, SurfaceParameterAxis.U), sagitta == 0 ? ExactRoundNetKind.Plane : ExactRoundNetKind.Cylinder, rails)
        {
            Sagitta = sagitta,
        };
        if (!foot2.OffsetFrom(foot1).Cross(joint.End.OffsetFrom(joint.Start)).TryUnitize(out var chordNormal))
            return false;
        var output = ImmutableArray.CreateBuilder<Brep>(source.Length);
        foreach (var bead in source)
        {
            if (!TryApplyWeldFaceLabel(bead, label, chordNormal, out var body))
                return false;
            output.Add(body!);
        }
        labelled = output.MoveToImmutable();
        return true;

        ExactRoundContact Contact(BrepFaceId id, Point2d uv, Point3d foot, double offset)
        {
            var support = GetFace(id).Surface;
            var (_, du, dv) = support.EvaluateWithDerivatives(uv.X, uv.Y);
            var sign = Math.Sign(center.OffsetFrom(foot).Dot(du.Cross(dv)));
            return new(BlendSupportKind.Plane, support, uv, sign * offset);
        }
    }

    private static bool TryApplyWeldFaceLabel(Brep bead, ExactRoundFaceLabel label, Vector3d chordNormal, out Brep? mapped,
        bool allowBilinearChord = false)
    {
        mapped = null;
        var match = -1;
        for (var i = 0; i < bead._faces.Length; i++)
        {
            var face = bead._faces[i];
            var plane = ReadPlane(face);
            var beadFace = label.Sagitta != 0 ? plane is null :
                TryReadChordNormal(face, plane, out var normal) && Math.Abs(normal.Dot(chordNormal)) > 1 - 1e-9;
            if (!beadFace)
                continue;
            if (match >= 0)
                return false;
            match = i;
        }
        if (match < 0 || !ExactRoundBuilder.CertifyExactRoundForm(label, bead._faces[match].Surface))
            return false;
        var faces = (BrepFace[])bead._faces.Clone();
        faces[match] = faces[match].WithSurfaceLabel(label);
        mapped = new(bead._vertices, bead._edges, bead._loops, faces, bead._shells, bead._regions,
            bead._authoredRadialUses, tolerance: bead.Tolerance);
        return true;

        bool TryReadChordNormal(BrepFace face, PlanarSurface3d? plane, out Vector3d normal)
        {
            if (plane is { } support)
                return support.AxisU.Cross(support.AxisV).TryUnitize(out normal);
            if (allowBilinearChord && face is { SurfaceLabel: null, Surface: { DegreeU: 1, DegreeV: 1,
                    ControlPointCountU: 2, ControlPointCountV: 2, Weights.IsEmpty: true } form })
            {
                // Translated corners can round independently. The normal identifies the chord candidate;
                // the complete exact form certificate still decides whether it may carry the definition.
                var midpoint = form.ActiveSurfaceBounds.Midpoint;
                var (_, du, dv) = form.EvaluateWithDerivatives(midpoint.X, midpoint.Y);
                return du.Cross(dv).TryUnitize(out normal);
            }
            normal = default;
            return false;
        }
    }
}
