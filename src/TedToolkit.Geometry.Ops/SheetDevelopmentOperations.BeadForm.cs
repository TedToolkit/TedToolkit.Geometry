// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's portable bead form operation. See NOTICE.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class SheetDevelopmentOperations
{
    /// <summary>Builds both formed skins of a portable sheet bead in the folded sheet.</summary>
    /// <param name="fold">The spatial fold and positions of the authored panel charts.</param>
    /// <param name="bead">The portable bead and its position on a panel.</param>
    /// <param name="thickness">The positive finite sheet thickness.</param>
    /// <param name="form">The flat opening and portable spatial skin faces on success.</param>
    /// <param name="failure">The failed geometry or placement check.</param>
    /// <returns>True when both skins and their crease boundaries can be constructed.</returns>
    public static bool TryBuildBeadForm(SheetFold fold, SheetBeadRecord bead, double thickness,
        [NotNullWhen(true)] out SheetBeadFormRecord? form, out SheetBeadFailure failure)
    {
        form = null;
        if (!SheetLayout.TryBuildBeadForm(fold, ReadBead(bead), thickness, out var built, out failure))
            return false;
        form = new([.. built.Opening.Select(WriteFlatPoint)], WriteFlatPoint(built.Center), [.. built.Faces.Select(WriteBeadFace)]);
        return true;
    }

    private static SheetBeadFormFaceRecord WriteBeadFace(SheetBeadFormFace face)
    {
        var id = new SheetBeadFaceIdRecord(face.Id.IsTop, (SheetBeadFacePartRecord)face.Id.Part,
            (SheetBeadProfilePartRecord?)face.Id.Section);
        SheetBeadExtrusionRecord? support = face.Extrusion is { } extrusion
            ? new(WriteBeadPoint(extrusion.Start), WriteBeadPoint(extrusion.Midpoint), WriteBeadPoint(extrusion.End),
                new(extrusion.Sweep.X, extrusion.Sweep.Y, extrusion.Sweep.Z)) : null;
        return new(id, [.. face.Boundary.Select(WriteBeadEdge)], support, WriteBeadPoint(face.Probe),
            new(face.Outward.X, face.Outward.Y, face.Outward.Z));
    }

    private static SheetBeadEdgeRecord WriteBeadEdge(SheetBeadEdge edge) => edge switch
    {
        SheetBeadEdge.Line line => new SheetBeadEdgeRecord.Line(WriteBeadPoint(line.Start), WriteBeadPoint(line.End)),
        SheetBeadEdge.CubicChain chain => new SheetBeadEdgeRecord.CubicChain([.. chain.Controls.Select(WriteBeadPoint)]),
        _ => throw new InvalidOperationException("Unknown formed bead edge."),
    };

    private static Coordinate3 WriteBeadPoint(Point3d point) => new(point.X, point.Y, point.Z);
}
