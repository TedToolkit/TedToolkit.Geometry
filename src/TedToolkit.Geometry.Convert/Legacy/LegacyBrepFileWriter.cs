// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep_data_write.rs and the radial encoding in solidcore-convert/src/brep.rs.

namespace TedToolkit.Geometry.Convert;

/// <summary>Writes an immutable boundary representation as a standalone legacy B-rep database file.</summary>
public static class LegacyBrepFileWriter
{
    private const ulong Version = LegacyBrepFileHeader.CurrentVersion;
    private const long NoObject = 9_999_999;
    private const long NoUvCurve = 999_999;
    private static readonly PlanarSurface3d UvPlane = new(default, new(1, 0, 0), new(0, 1, 0));

    /// <summary>Encodes the oriented topology and geometry of one body in legacy database version 42.</summary>
    /// <param name="body">A body with valid topology and encodable geometry.</param>
    /// <param name="encoding">The ASCII encoding or binary byte order.</param>
    /// <returns>The complete standalone file.</returns>
    /// <remarks>Surfaces use the face's original spline chart. Certified ball patches carry their sphere definition.
    /// Cone, cylinder, and sphere faces retained directly from a version-42 standalone import carry their decoded definitions.
    /// Original version-42 extrusion faces retain their decoded definitions.
    /// General revolution faces retain their decoded definitions when the stored generator is a spatial spline.
    /// Original version-42 ring torus faces retain their decoded definitions when the stored spline certifies the support.
    /// Spatial circle and ellipse carriers on the original version-42 imported body retain their decoded parameters.
    /// The writer uses spline geometry for other procedural and analytic face labels.
    /// A positive authored face tolerance is stored directly. A default face stores the full-width body zone.
    /// The format uses its default body color and omits application attributes.</remarks>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The encoding is invalid.</exception>
    /// <exception cref="ArgumentException">The body has invalid topology.</exception>
    /// <exception cref="NotSupportedException">A geometric record or topology attachment cannot be encoded.</exception>
    /// <exception cref="ArithmeticException">A geometric value cannot be represented.</exception>
    public static byte[] Write(Brep body, LegacyDatabaseEncoding encoding)
    {
        ArgumentNullException.ThrowIfNull(body);
        var writer = LegacyBrepFileHeader.CreateWriter(encoding);
        var issues = body.CheckTopology();
        if (issues.Length > 0)
            throw new ArgumentException($"The B-rep topology is invalid ({issues[0]}).", nameof(body));

        var layout = new Layout(body);
        new FileTables(writer).Write(body, layout);
        foreach (var (index, uv) in layout.UvCurves.Index())
        {
            WriteGeometryIndex(writer, index, " - UV-Curve:\n"u8);
            LegacyCurveWriter.WriteParameterBoundary(writer, uv, Version, 0);
        }
        WriteSection(writer, "// 3D-Curve Data\n"u8, body.Edges.Length);
        var edgeIndex = 0;
        foreach (var edge in body.Edges)
        {
            var id = new BrepEdgeId(edgeIndex);
            WriteGeometryIndex(writer, edgeIndex++, " - 3D-Curve:\n"u8);
            if (LegacyBrepFileReader.TryGetStoredSpatialConic(body, id, out var conic))
                LegacyCurveWriter.WriteCurve(writer, conic, Version, 0, nativeBooleanOrder: true);
            else
                LegacyCurveWriter.WriteCurve(writer, edge.Curve, Version, 0);
        }
        WriteSection(writer, "// Surface Data\n"u8, body.Faces.Length);
        var faceIndex = 0;
        foreach (var face in body.Faces)
        {
            WriteGeometryIndex(writer, faceIndex++, " - Surface:\n"u8);
            if (face.Plane is { } plane)
                writer.AppendRecord(LegacySurfaceWriter.Write(plane, FaceDomain(face), Version, encoding));
            else if (face.SurfaceLabel is BallPatchLabel { Radius: > 0 } ball &&
                LegacySurfaceEvaluation.HasClampedDomain(face.NurbsForm) &&
                BallPatchSurface3d.TryCreate(face.NurbsForm, ball, out var patch))
                LegacySurfaceWriter.WriteSurface(writer, patch, Version, 0);
            else if (LegacyBrepFileReader.TryGetStoredFaceSurface(face, out var storedSurface))
                LegacySurfaceWriter.WriteSurface(writer, storedSurface, Version, 0, nativeBrepSurface: true);
            else
                LegacySurfaceWriter.WriteSurface(writer, face.NurbsForm, Version, 0);
        }
        return writer.ToArray();
    }

    private static Bounds2d FaceDomain(BrepFace face) => face.ModeledDomain ?? face.Surface.ActiveSurfaceBounds;

    private static void WriteSection(LegacyDatabaseWriter writer, ReadOnlySpan<byte> heading, int count)
    {
        writer.Text("\n"u8);
        writer.Text(heading);
        writer.LongField(count);
    }

    private static void WriteGeometryIndex(LegacyDatabaseWriter writer, int index, ReadOnlySpan<byte> label)
    {
        if (writer.IsAscii)
        {
            writer.WriteInt64(index);
            writer.Text(label);
        }
    }

    private readonly record struct RegionRow(int ShellCount, int FirstShell, bool IsVoid);
    private readonly record struct ShellRow(int Kind, int First, int FaceCount = 0);
    private readonly record struct LoopRow(int Kind, int First, int Count = 0);
    private readonly record struct EdgeUseRow(int Kind, int Entity, int Owner, bool Same, long Uv, long Next = 0, long MateNext = 0);

    private sealed class Layout
    {
        internal List<RegionRow> Regions { get; } = [];
        internal List<ShellRow> Shells { get; } = [];
        internal List<BrepFaceUse> FaceUses { get; } = [];
        internal List<LoopRow> Loops { get; } = [];
        internal List<EdgeUseRow> EdgeUses { get; } = [];
        internal List<ICurve2d> UvCurves { get; } = [];
        internal int[] FirstLoop { get; }
        internal long[] Primary { get; }

        internal Layout(Brep body)
        {
            FirstLoop = new int[body.Faces.Length];
            Primary = new long[body.Edges.Length];
            Array.Fill(Primary, NoObject);

            foreach (var region in body.Regions)
            {
                Regions.Add(new(region.Shells.Length, Shells.Count, region.IsVoid));
                foreach (var shellId in region.Shells)
                    AddShell(body.GetShell(shellId));
            }

            var references = new Dictionary<BrepEdgeUseReference, int>();
            for (var i = 0; i < body.Faces.Length; i++)
            {
                FirstLoop[i] = Loops.Count;
                var face = body.Faces[i];
                for (var j = 0; j < face.Loops.Length; j++)
                {
                    var loop = body.GetLoop(face.Loops[j]);
                    if (loop.Vertex is { } point)
                    {
                        Loops.Add(new(1, point.Index));
                        continue;
                    }

                    var owner = Loops.Count;
                    Loops.Add(new(0, EdgeUses.Count, loop.TrimCount));
                    for (var k = 0; k < loop.TrimCount; k++)
                    {
                        var trim = loop.GetTrim(k);
                        var uv = AddUvCurve(trim.ParameterCurve);
                        if (trim.Edge is { } edge)
                        {
                            references.Add(new(new(i), j, k, trim.IsReversed), EdgeUses.Count);
                            EdgeUses.Add(new(0, edge.Index, owner, !trim.IsReversed, uv));
                        }
                        else if (trim.SingularVertex is { } vertex)
                            EdgeUses.Add(new(3, vertex.Index, owner, !trim.IsReversed, uv));
                        else
                            throw new NotSupportedException("A trim has no edge or pole vertex.");
                    }
                }
            }

            for (var edge = 0; edge < Primary.Length; edge++)
            {
                if (body.Edges[edge] is { StartVertex: null } or { EndVertex: null })
                    throw new NotSupportedException("A legacy edge requires both endpoint vertices.");
                var radial = body.GetRadialEdgeUses(new(edge));
                if (radial.IsEmpty)
                {
                    if (Primary[edge] == NoObject)
                        throw new NotSupportedException("A legacy edge requires a primary use.");
                    continue;
                }
                if (Primary[edge] != NoObject)
                    throw new NotSupportedException("An edge cannot belong to both a wire and a face loop.");
                Primary[edge] = Entry(radial[0]);
                for (var i = 0; i < radial.Length; i++)
                {
                    var current = radial[i];
                    var row = references[current];
                    var next = Entry(radial[(i + 1) % radial.Length]);
                    // Enter the pair on its upper or lower side and leave from its mate.
                    EdgeUses[row] = current.IsUpper
                        ? EdgeUses[row] with { Next = ~row, MateNext = next }
                        : EdgeUses[row] with { Next = next, MateNext = row };
                }
            }

            long Entry(BrepEdgeUseReference use) => use.IsUpper ? references[use] : ~references[use];
        }

        private void AddShell(BrepShell shell)
        {
            if (shell.Vertex is { } point)
                Shells.Add(new(2, point.Index));
            else if (!shell.WireEdges.IsEmpty)
            {
                if (shell.WireEdges.Length > 1 && !shell.Faces.IsEmpty)
                    throw new NotSupportedException("A legacy multi-edge wire shell must contain only wire edges.");
                // The shell row names the first edge. The remaining members are read in edge-table order
                // from their primary wire uses, each of which names this shell.
                var wires = shell.WireEdges;
                for (var i = 0; i < wires.Length; i++)
                {
                    var edge = wires[i].Index;
                    if (i > 1 && edge <= wires[i - 1].Index)
                        throw new NotSupportedException("The legacy wire shell cannot retain its member order.");
                    if (Primary[edge] != NoObject)
                        throw new NotSupportedException("A wire edge has more than one shell.");
                    Primary[edge] = EdgeUses.Count;
                    EdgeUses.Add(new(2, edge, Shells.Count, true, NoObject));
                }
                Shells.Add(new(1, wires[0].Index));
            }
            else
            {
                Shells.Add(new(0, FaceUses.Count, shell.Faces.Length));
                foreach (var faceUse in shell.Faces)
                    FaceUses.Add(faceUse);
            }
        }

        private int AddUvCurve(ICurve3d curve)
        {
            if (UvCurves.Count == NoUvCurve)
                throw new NotSupportedException("The legacy UV curve index limit was exceeded.");
            var index = UvCurves.Count;
            var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
            while (curve is BoundedUvCurve bounded)
                curve = bounded.Source;
            if (range.HasSameBounds(curve.DomainStart, curve.DomainEnd) &&
                curve is ICurve2d uv && curve is BSplineCurve2d or HomogeneousBSplineCurve2d)
                UvCurves.Add(uv);
            else if (SurfaceParameterCurves.OnPlane(UvPlane, curve, range) is { } projected)
                UvCurves.Add(projected);
            else if (BrepCurveGeometry.ReadExactAffineSpline(curve, range) is { } exact &&
                SurfaceParameterCurves.OnPlane(UvPlane, exact, range) is { } equivalent)
                UvCurves.Add(equivalent);
            else
                throw new NotSupportedException($"The legacy database cannot encode the UV curve {curve.GetType().Name} exactly.");
            return index;
        }
    }

    private sealed class FileTables(LegacyDatabaseWriter writer)
    {
        internal void Write(Brep body, Layout data)
        {
            writer.Text("// B-rep starts\n"u8);
            writer.Reals([1, 0, 0]);
            writer.Reals([2 * body.Tolerance]);
            writer.FlagField(body.IsManifoldSolid);
            writer.FlagField(false);

            WriteSection(writer, "// Region Data\n"u8, data.Regions.Count);
            writer.LongField(0);
            writer.Text("// Index, Flags, User IDs, Shell Count, First Shell, Is Void\n"u8);
            foreach (var (index, region) in data.Regions.Index())
            {
                Prefix(index);
                Integer(region.ShellCount);
                Integer(region.FirstShell);
                Flag(region.IsVoid);
                EndRow();
            }

            WriteShells(data);
            WriteSection(writer, "// Composite Face Data\n"u8, 0);
            WriteSection(writer, "// Faceuse Data\n"u8, data.FaceUses.Count);
            writer.Text("// Index, Flags, User IDs, Face, Orientation\n"u8);
            foreach (var (index, use) in data.FaceUses.Index())
            {
                Prefix(index);
                Integer(use.Face.Index);
                Flag(!use.IsReversed);
                EndRow();
            }

            WriteFacesAndLoops(body, data);
            WriteSection(writer, "// Composite Edge Data\n"u8, 0);
            WriteEdgeUses(data.EdgeUses);
            WriteEdgesAndVertices(body, data.Primary);
            WriteSection(writer, "// UV-Curve Data\n"u8, data.UvCurves.Count);
        }

        private void WriteShells(Layout data)
        {
            WriteSection(writer, "// Shell Data\n"u8, data.Shells.Count);
            writer.Text("// Index, Flags, User IDs, 0, Orientation, Faceuse Count, First Faceuse\n"u8);
            writer.Text("// Index, Flags, User IDs, 1, First Wire Edge\n"u8);
            writer.Text("// Index, Flags, User IDs, 2, Isolated Vertex\n"u8);
            foreach (var (index, shell) in data.Shells.Index())
            {
                Prefix(index);
                Integer(shell.Kind);
                if (shell.Kind == 0)
                {
                    if (writer.IsAscii)
                        Flag(true);
                    Integer(shell.FaceCount);
                }
                Integer(shell.First);
                if (shell.Kind == 0 && !writer.IsAscii)
                    Flag(true);
                EndRow();
            }
        }

        private void WriteFacesAndLoops(Brep body, Layout data)
        {
            WriteSection(writer, "// Face Data\n"u8, body.Faces.Length);
            writer.Text("// Index, Flags, User IDs, Tolerance, Surface, First Loop, Loop Count, Rectangular Trim\n"u8);
            writer.Text("// UMin, UMax, VMin, VMax\n"u8);
            for (var i = 0; i < body.Faces.Length; i++)
            {
                var face = body.Faces[i];
                var domain = FaceDomain(face);
                Prefix(i);
                if (!writer.IsAscii)
                    WriteDomain(domain);
                Real(face.Tolerance > 0 ? face.Tolerance : 2 * body.Tolerance);
                Integer(i);
                Integer(data.FirstLoop[i]);
                Integer(face.Loops.Length);
                Flag(false);
                EndRow();
                if (writer.IsAscii)
                    WriteDomain(domain);
            }

            WriteSection(writer, "// Loop Data\n"u8, data.Loops.Count);
            writer.Text("// Index, Flags, User IDs, 0, Edgeuse Count, First Edgeuse\n"u8);
            writer.Text("// Index, Flags, User IDs, 1, Vertex\n"u8);
            foreach (var (index, loop) in data.Loops.Index())
            {
                Prefix(index);
                Integer(loop.Kind);
                if (loop.Kind == 0)
                    Integer(loop.Count);
                Integer(loop.First);
                EndRow();
            }
        }

        private void WriteEdgeUses(List<EdgeUseRow> edgeUses)
        {
            WriteSection(writer, "// Edgeuse Data\n"u8, edgeUses.Count);
            writer.Text("// Index, Flags, User IDs, Mate Flags and IDs, 0, Edge, Loop, Orientation, UV, Next, Mate Next\n"u8);
            writer.Text("// Index, Flags, User IDs, Mate Flags and IDs, 1, Vertex, Loop, Orientation, UV\n"u8);
            writer.Text("// Index, Flags, User IDs, Mate Flags and IDs, 2, Edge, Shell, Orientation, UV\n"u8);
            writer.Text("// Index, Flags, User IDs, Mate Flags and IDs, 3, Pole Vertex, Loop, Orientation, UV\n"u8);
            foreach (var (index, use) in edgeUses.Index())
            {
                Prefix(index, 6);
                Integer(use.Kind);
                Integer(use.Entity);
                Integer(use.Owner);
                Flag(use.Same);
                Integer(use.Uv);
                if (use.Kind == 0)
                {
                    Integer(use.Next);
                    Integer(use.MateNext);
                }
                EndRow();
            }
        }

        private void WriteEdgesAndVertices(Brep body, long[] primary)
        {
            WriteSection(writer, "// Edge Data\n"u8, body.Edges.Length);
            writer.Text("// Index, Flags, User IDs, Tolerance, Curve, Start Vertex, End Vertex, Primary Use, Min, Max\n"u8);
            for (var i = 0; i < body.Edges.Length; i++)
            {
                var edge = body.Edges[i];
                Prefix(i);
                Real(edge.Tolerance);
                Integer(i);
                Integer(edge.StartVertex!.Value.Index);
                Integer(edge.EndVertex!.Value.Index);
                Integer(primary[i]);
                Real(edge.Interval.Min);
                Real(edge.Interval.Max);
                EndRow();
            }

            WriteSection(writer, "// Vertex Data\n"u8, body.Vertices.Length);
            writer.Text("// Index, Flags, User IDs, Tolerance, X, Y, Z\n"u8);
            for (var i = 0; i < body.Vertices.Length; i++)
            {
                var vertex = body.Vertices[i];
                Prefix(i);
                Real(vertex.Tolerance);
                Real(vertex.Point.X);
                Real(vertex.Point.Y);
                Real(vertex.Point.Z);
                EndRow();
            }
        }

        private void WriteDomain(Bounds2d domain) => writer.Reals([domain.Min.X, domain.Max.X, domain.Min.Y, domain.Max.Y]);

        private void Prefix(int index, int fields = 3)
        {
            if (writer.IsAscii)
                writer.WriteInt64(index);
            for (var i = 0; i < fields; i++)
                Integer(0);
        }

        private void Integer(long value) { writer.Text(" "u8); writer.WriteInt64(value); }
        private void Real(double value) { writer.Text(" "u8); writer.WriteDouble(value); }
        private void Flag(bool value) { writer.Text(" "u8); writer.WriteFlag(value); }
        private void EndRow() => writer.Text("\n"u8);
    }
}
