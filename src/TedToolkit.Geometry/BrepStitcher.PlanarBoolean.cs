namespace TedToolkit.Geometry;

public static partial class BrepStitcher
{
    internal static Brep CombinePlanarSheets(Brep first, Brep second, PlanarBooleanOperation operation, double tolerance,
        CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var left = ReadPatches(first);
        var right = ReadPatches(second);
        if (left.Length + right.Length == 0)
            return new([], [], [], [], [], [new(true, [])], tolerance);

        var anchor = left.Length > 0 ? left[0] : right[0];
        var frame = anchor.Frame;
        var plane = new PlanarSurface3d(frame.Origin, frame.XAxis, frame.YAxis);
        var bounds = Bounds2d.Empty;
        var epsilon = anchor.Epsilon;
        var a = Map(left);
        var b = Map(right);
        var margin = Math.Max(bounds.Width, bounds.Height);
        if (!(margin > 0) || !double.IsFinite(margin))
            throw new ArithmeticException("The planar Boolean extent exceeds double precision.");
        var enclosing = new Bounds2d(bounds.Min.X - margin, bounds.Min.Y - margin, bounds.Max.X + margin, bounds.Max.Y + margin);
        Point2d[] outside = [enclosing.Min, new(enclosing.Max.X, enclosing.Min.Y), enclosing.Max, new(enclosing.Min.X, enclosing.Max.Y)];
        if (outside.Any(uv => !double.IsFinite(uv.X) || !double.IsFinite(uv.Y)))
            throw new ArithmeticException("The planar Boolean extent exceeds double precision.");
        var cuts = a.Concat(b).SelectMany(PlanarArrangement.Segments).ToArray();
        var arrangement = new PlanarArrangement([outside], cuts, epsilon);
        var selected = arrangement.Build(cancellationToken).Select(cell =>
        {
            cancellationToken.ThrowIfCancellationRequested();
            var primaryFace = Array.FindIndex(a, polygon => PlanarArrangement.Contains(cell.Interior, polygon, 0, includeBoundary: false));
            var insideA = primaryFace >= 0;
            var insideB = b.Any(polygon => PlanarArrangement.Contains(cell.Interior, polygon, 0, includeBoundary: false));
            var keep = operation switch
            {
                PlanarBooleanOperation.Union or PlanarBooleanOperation.Merge => insideA || insideB,
                PlanarBooleanOperation.Intersection => insideA && insideB,
                PlanarBooleanOperation.Difference => insideA && !insideB,
                _ => insideA != insideB,
            };
            return (Cell: cell, PrimaryFace: primaryFace, Keep: keep);
        }).Where(selection => selection.Keep);
        var firstShells = new int[first.Faces.Length];
        for (var i = 0; i < first.Shells.Length; i++)
            foreach (var face in first.Shells[i].Faces)
                firstShells[face.Face.Index] = i;
        var polygons = operation == PlanarBooleanOperation.Merge
            ? selected.Select(selection => (selection.Cell.Loops,
                SourceShell: selection.PrimaryFace >= 0 ? firstShells[selection.PrimaryFace] : -1)).ToArray()
            : PlanarArrangement.JoinCells(selected.Select(selection => selection.Cell), epsilon, cancellationToken)
                .Select(polygon => (polygon, SourceShell: -1)).ToArray();

        var vertices = new List<BrepVertex>();
        var edges = new List<BrepEdge>();
        var loops = new List<BrepLoop>();
        var faces = new List<BrepFace>();
        var shellUses = new List<List<BrepFaceUse>>();
        var primaryShells = new Dictionary<int, List<BrepFaceUse>>();
        var sharedVertices = new Dictionary<(int Shell, Point2d Point), BrepVertexId>();
        var sharedEdges = new Dictionary<(BrepVertexId First, BrepVertexId Second), BrepEdgeId>();
        foreach (var (polygon, sourceShell) in polygons)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var faceBounds = Bounds2d.Empty;
            var faceLoops = new BrepLoopId[polygon.Length];
            for (var i = 0; i < polygon.Length; i++)
            {
                var ring = polygon[i];
                var ids = new BrepVertexId[ring.Length];
                for (var j = 0; j < ring.Length; j++)
                {
                    var uv = ring[j];
                    faceBounds = faceBounds.Include(uv);
                    ids[j] = GetVertex(sourceShell, uv);
                }
                var uses = new BrepEdgeUse[ring.Length];
                for (var j = 0; j < uses.Length; j++)
                {
                    var next = (j + 1) % uses.Length;
                    var start = ids[j];
                    var end = ids[next];
                    var key = start.Index < end.Index ? (start, end) : (end, start);
                    if (!sharedEdges.TryGetValue(key, out var edge))
                    {
                        if (!LineSegment3d.TryCreate(vertices[start.Index].Point, vertices[end.Index].Point, out var model))
                            throw new ArithmeticException("A planar Boolean contour edge collapses at the available precision.");
                        edge = new(edges.Count);
                        edges.Add(new(model, new(0, 1), start, end));
                        if (sourceShell >= 0)
                            sharedEdges.Add(key, edge);
                    }
                    Point3d uvStart = new(ring[j].X, ring[j].Y, 0), uvEnd = new(ring[next].X, ring[next].Y, 0);
                    var reversed = edges[edge.Index].StartVertex != start;
                    uses[j] = new(edge, reversed, reversed ? new LineSegment3d(uvEnd, uvStart) : new LineSegment3d(uvStart, uvEnd));
                }
                faceLoops[i] = new(loops.Count);
                loops.Add(new(uses));
            }
            var face = new BrepFaceId(faces.Count);
            faces.Add(new(plane, faceBounds, faceLoops));
            if (sourceShell < 0)
            {
                shellUses.Add([new(face, false), new(face, true)]);
                continue;
            }
            if (!primaryShells.TryGetValue(sourceShell, out var usesInShell))
            {
                primaryShells.Add(sourceShell, usesInShell = []);
                shellUses.Add(usesInShell);
            }
            usesInShell.Add(new(face, false));
            usesInShell.Add(new(face, true));
        }
        var shells = shellUses.Select(uses => new BrepShell(new(0), uses.ToArray())).ToArray();
        return new([.. vertices], [.. edges], [.. loops], [.. faces], shells,
            [new(true, Enumerable.Range(0, shells.Length).Select(i => new BrepShellId(i)).ToArray())], tolerance);

        BrepVertexId GetVertex(int sourceShell, Point2d uv)
        {
            var id = new BrepVertexId(vertices.Count);
            if (sourceShell >= 0 && !sharedVertices.TryAdd((sourceShell, uv), id))
                return sharedVertices[(sourceShell, uv)];
            vertices.Add(new(frame.ToWorld(new Point3d(uv.X, uv.Y, 0))));
            return id;
        }

        PlanarImprintPatch[] ReadPatches(Brep body)
        {
            if (body.Faces.IsEmpty && body.Edges.IsEmpty && body.Vertices.IsEmpty)
                return [];
            if (body.Faces.IsEmpty || body.GetMaterialCensus() != (0, 0))
                throw new NotSupportedException("Planar Boolean operands must be sheets without wires or isolated vertices.");
            foreach (var shell in body.Shells)
                if (shell.Vertex.HasValue || !shell.WireEdges.IsEmpty)
                    throw new NotSupportedException("Planar Boolean operands must be sheets without wires or isolated vertices.");
            var patches = new PlanarImprintPatch[body.Faces.Length];
            for (var i = 0; i < patches.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                patches[i] = PlanarImprintPatch.TryCreate(body, new(i)) ??
                    throw new NotSupportedException("Planar Boolean faces require affine supports and straight boundary edges.");
            }
            return patches;
        }

        Point2d[][][] Map(PlanarImprintPatch[] patches)
        {
            var result = new Point2d[patches.Length][][];
            for (var i = 0; i < result.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var patch = patches[i];
                if (patch.Frame.ZAxis.Cross(frame.ZAxis).Length > 1e-12 ||
                    Math.Abs(frame.ToLocal(patch.Frame.Origin).Z) >= 2 * tolerance)
                    throw new NotSupportedException("Planar Boolean faces must lie on one common plane.");
                epsilon = Math.Max(epsilon, patch.Epsilon);
                result[i] = Array.ConvertAll(patch.Boundary, loop => Array.ConvertAll(loop, uv =>
                {
                    var local = frame.ToLocal(patch.Lift(uv));
                    if (!local.IsFinite || Math.Abs(local.Z) >= 2 * tolerance)
                        throw new NotSupportedException("Planar Boolean boundaries must fit the common plane.");
                    var point = new Point2d(local.X, local.Y);
                    bounds = bounds.Include(point);
                    return point;
                }));
            }
            return result;
        }
    }
}
