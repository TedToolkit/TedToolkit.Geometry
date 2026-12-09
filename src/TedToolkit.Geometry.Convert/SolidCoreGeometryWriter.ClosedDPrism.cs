// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the native input boundary from kernel gallery case #485.

using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry.Convert;

internal static partial class SolidCoreGeometryWriter
{
    internal static SolidCoreNativeBrepFile WriteClosedDPrism(BrepRecord record, bool preserveBoundaries)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        if (!HasDPrismSize(record))
            throw UnsupportedDPrism();
        record = record.CreateCanonicalPart().Record;
        var plan = PrepareDPrism(record);
        var file = WriteCylindricalBoundaries(record, preserveBoundaries, plan, out var restored, preserveNativeLineBasis: true);
        _ = PrepareDPrism(restored);
        if (!HasSameCylindricalBoundaryIdentity(record, restored, plan))
            throw UnsupportedDPrism();
        for (var index = 0; index < record.Edges.Length; index++)
            if (record.Edges[index].NativeCarrier is { Kind: NativeEdgeCarrierKind.BareLine } line &&
                restored.Edges[index].NativeCarrier != line)
                throw UnsupportedDPrism();
        return file;
    }

    private static bool HasDPrismSize(BrepRecord record) =>
        record is { Faces.Length: 4, Loops.Length: 4, Edges.Length: 6, Vertices.Length: 4 } &&
        record.Shells is [{ Vertex: null, WireEdges.IsEmpty: true, Faces.Length: 4 }];

    private static AnnularSectorPlan PrepareDPrism(BrepRecord record)
    {
        if (!HasDPrismSize(record) || record.Regions is not
            [
                { IsExterior: true, IsVoid: false, Shells: [{ Shell: 0 } exterior] },
                { IsExterior: false, IsVoid: false, Shells: [{ Shell: 0 } material] },
            ] || material.IsReversed == exterior.IsReversed ||
            record.Shells[0].Faces.Any(side => !(side.IsReversed ^ material.IsReversed)) ||
            record.Faces.Any(face => face is not { Loops.Length: 1, FirstSideIsReversed: false, ProceduralBlend: null,
                ScrewSweep: null, NativeScrewSweepProvenance: null, Draft: null, MassAttribute: null }) ||
            record.Loops.Any(loop => loop is not { Vertex: null, Trims.Length: 2 or 4 } ||
                loop.Trims.Any(trim => trim is not { Edge: not null, SingularVertex: null, ParameterInterval: null })) ||
            record.Edges.Any(edge => edge is not { StartVertex: int start, EndVertex: int end,
                Uses: [{ } a, { } b], MassAttribute: null, IsRayTraversalReversed: false } ||
                start == end || a.Face == b.Face || a.IsUpper == b.IsUpper) ||
            record.Vertices.Any(vertex => vertex.MassAttribute is not null))
            throw UnsupportedDPrism();
        var walls = Enumerable.Range(0, record.Faces.Length)
            .Where(index => record.Faces[index].SurfaceLabel is CylinderSurfaceRecord).ToArray();
        if (walls is not [var wallIndex] || record.Faces[wallIndex].SurfaceLabel is not CylinderSurfaceRecord label ||
            record.Loops[record.Faces[wallIndex].Loops[0]].Trims.Length != 4)
            throw UnsupportedDPrism();

        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var (bodyZone, edgeZones, vertexZones) = ReadClosedZones(record, body.Tolerance);
        var reach = NativeLineReach(bodyZone);
        var margin = ((Interval)Math.Max(bodyZone, Math.Max(edgeZones.Max(), vertexZones.Max()))).TightMultiply(4).High;
        var frame = ReadFrame(label.Frame);
        if (!(reach > 0 && label.Radius > margin) || !HasNativeCylinderFrame(frame) || !body.IsManifoldSolid ||
            body.GetMaterialCensus() != (1, 0) || !body.WithTolerance(bodyZone).CheckBrep(BrepValidationLevel.Full).IsValid ||
            body.GetCertifiedVolumeSign() != BrepVolumeSign.Positive)
            throw UnsupportedDPrism();

        var wall = ReadSectorWall(record, body, wallIndex, label, frame, reach, transposed: false, nativeLineZone: bodyZone);
        var height = wall.Height;
        if (wall.Quarters != 2 || !(height > margin) || record.Edges[wall.BottomRim].CurveLabel is not CircleRecord ||
            record.Edges[wall.TopRim].CurveLabel is not CircleRecord)
            throw UnsupportedDPrism();
        var faces = new SectorFace[record.Faces.Length];
        faces[wallIndex] = wall.Face;

        int? bottomChord = null;
        int? topChord = null;
        var flatIndex = -1;
        for (var index = 0; index < faces.Length; index++)
        {
            if (index == wallIndex)
                continue;
            var face = record.Faces[index];
            if (face is not { Plane: not null, Surface: null, SurfaceLabel: null, ModeledDomain: not null })
                throw UnsupportedDPrism();
            var loop = record.Loops[face.Loops[0]];
            if (loop.Trims is [{ Edge: int a }, { Edge: int b }])
            {
                var lower = a == wall.BottomRim || b == wall.BottomRim;
                var upper = a == wall.TopRim || b == wall.TopRim;
                if (lower == upper || (lower ? bottomChord : topChord).HasValue)
                    throw UnsupportedDPrism();
                var station = lower ? 0 : height;
                var rim = lower ? wall.BottomRim : wall.TopRim;
                var chord = a == rim ? b : a;
                var plane = ReadCylinderCap(face, body.GetFace(new(index)), frame, station, reach, out var domain);
                faces[index] = ReadSectorPlanarFace(record, body, loop, plane, domain,
                    lower ? frame.ZAxis.Scale(-1) : frame.ZAxis, [rim], [Diameter(station)], reach, bodyZone);
                if (lower)
                    bottomChord = chord;
                else
                    topChord = chord;
            }
            else if (flatIndex == -1 && loop.Trims.Length == 4)
                flatIndex = index;
            else
                throw UnsupportedDPrism();
        }

        if (flatIndex < 0 || bottomChord is not int bottom || topChord is not int top)
            throw UnsupportedDPrism();
        var flat = record.Faces[flatIndex];
        var flatLoop = record.Loops[flat.Loops[0]];
        if (!flatLoop.Trims.Select(trim => trim.Edge!.Value).ToHashSet().SetEquals([bottom, top, wall.StartLine, wall.EndLine]))
            throw UnsupportedDPrism();
        // The same two diameter chords and two axial ruling edges close the flat rectangle.
        // The proved wall advances through +Y, so this face's material normal must point to -Y.
        faces[flatIndex] = ReadSectorPlanarFace(record, body, flatLoop, flat.Plane!, flat.ModeledDomain!.Value,
            frame.YAxis.Scale(-1), [], [Diameter(0), Diameter(height), (Site(-1, 0), Site(-1, height)),
                (Site(1, 0), Site(1, height))], reach, bodyZone);
        return new(faces, bodyZone, edgeZones, vertexZones);

        (Point3d, Point3d) Diameter(double station) => (Site(-1, station), Site(1, station));
        Point3d Site(int sign, double station) => frame.Origin.Along(frame.ZAxis, station).Along(frame.XAxis, sign * label.Radius);
    }

    private static NotSupportedException UnsupportedDPrism() =>
        new("Native D-prism output requires one complete half-turn cylinder, two semicircular caps, and a single rectangular diameter face.");
}
