// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts exact weld face classification in SolidCore's blend/weld_bead.rs. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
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

    private static bool TryApplyWeldFaceLabel(Brep bead, ExactRoundFaceLabel label, Vector3d chordNormal, out Brep? mapped)
    {
        mapped = null;
        var match = -1;
        for (var i = 0; i < bead._faces.Length; i++)
        {
            var face = bead._faces[i];
            var plane = ReadPlane(face);
            var beadFace = label.Sagitta != 0 ? plane is null :
                plane is { } support && support.AxisU.Cross(support.AxisV).TryUnitize(out var normal) &&
                Math.Abs(normal.Dot(chordNormal)) > 1 - 1e-9;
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
    }
}
