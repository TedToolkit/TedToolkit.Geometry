namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static Brep? ValidateTangentUnion(Brep? trial, BrepBooleanTrace? provenance, BrepTangentUnionTracking? tracking,
        CancellationToken cancellationToken)
    {
        if (trial is null || !trial.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return null;
        if (provenance is not null)
        {
            cancellationToken.ThrowIfCancellationRequested();
            provenance.TangentUnion = tracking?.Selection ??
                throw new InvalidOperationException("The tangent Boolean result has no application value origins.");
        }
        return trial;
    }
}

public sealed partial class BrepProvenance
{
    private static BrepProvenance AfterTangentUnion(Brep body, BrepProvenance first, BrepProvenance second,
        BrepTangentUnionSelection selection, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var (a, b) = selection.CylinderIsOther ? (selection.Panel, selection.Cylinder) : (selection.Cylinder, selection.Panel);
        var firstFaces = a.Faces.Count == 0 ? first._faces : ApplyEdits(first._faces, a.Faces);
        var firstEdges = a.Edges.Count == 0 ? first._edges : ApplyEdits(first._edges, a.Edges);
        cancellationToken.ThrowIfCancellationRequested();
        var secondFaces = b.Faces.Count == 0 ? second._faces : ApplyEdits(second._faces, b.Faces);
        var secondEdges = b.Edges.Count == 0 ? second._edges : ApplyEdits(second._edges, b.Edges);
        cancellationToken.ThrowIfCancellationRequested();
        return new(body, SelectOperands(firstFaces, secondFaces, selection.Faces),
            SelectOperands(firstEdges, secondEdges, selection.Edges), SelectOperands(first._vertices, second._vertices, selection.Vertices));
    }
}

internal sealed class BrepTangentUnionTracking(bool cylinderIsOther)
{
    internal BrepPlanarFaceSplitTracking Panel { get; } = new();
    internal BrepImprintEdits Cylinder { get; } = new([], []);
    internal BrepTangentUnionSelection? Selection { get; private set; }

    internal void RecordSelection(Brep cylinder, Brep result, Dictionary<BrepEdgeId, BrepEdgeId> edges,
        Dictionary<BrepVertexId, BrepVertexId> vertices)
    {
        var faces = new (bool Other, int Index)[result.Faces.Length];
        var edgeSources = new (bool Other, int Index)[result.Edges.Length];
        var vertexSources = new (bool Other, int Index)[result.Vertices.Length];

        // Compose appends the panel after the cylinder. Keeping all faces preserves that face order.
        for (var i = 0; i < faces.Length; i++)
            faces[i] = Source(i, cylinder.Faces.Length, Panel.Faces);
        foreach (var (before, after) in edges)
            edgeSources[after.Index] = Source(before.Index, cylinder.Edges.Length, Panel.Edges);
        foreach (var (before, after) in vertices)
            vertexSources[after.Index] = Source(before.Index, cylinder.Vertices.Length, Panel.Vertices);
        Selection = new(cylinderIsOther, Panel.Edits, Cylinder, faces, edgeSources, vertexSources);

        (bool Other, int Index) Source(int index, int cylinderCount, int[] panelSources) => index < cylinderCount
            ? (cylinderIsOther, index)
            : (!cylinderIsOther, panelSources[index - cylinderCount]);
    }
}

internal sealed record BrepTangentUnionSelection(bool CylinderIsOther, BrepImprintEdits Panel, BrepImprintEdits Cylinder,
    (bool Other, int Index)[] Faces, (bool Other, int Index)[] Edges,
    (bool Other, int Index)[] Vertices);

internal sealed class BrepPlanarFaceSplitTracking
{
    internal BrepImprintEdits Edits { get; } = new([], []);
    internal int[] Faces { get; private set; } = [];
    internal int[] Edges { get; private set; } = [];
    internal int[] Vertices { get; private set; } = [];

    internal void Record(Brep source, BrepFaceId face, List<(BrepFaceId Source, Point3d? Interior)> fragments,
        Dictionary<BrepEdgeId, List<BrepEdgeId>> pieces, Dictionary<BrepEdgeId, BrepEdgeId> edges,
        Dictionary<BrepVertexId, BrepVertexId> vertices)
    {
        Faces = new int[fragments.Count];
        Edges = new int[edges.Count];
        Vertices = new int[vertices.Count];
        var retained = false;
        var nextChild = source.Faces.Length;
        for (var i = 0; i < fragments.Count; i++)
        {
            var original = fragments[i].Source;
            if (original != face || !retained)
            {
                Faces[i] = original.Index;
                retained |= original == face;
                continue;
            }
            Faces[i] = nextChild++;
            Edits.Faces.Add(new(BrepProvenanceEditKind.Split, original.Index, Faces[i]));
        }
        foreach (var (parent, descendants) in pieces.OrderBy(entry => entry.Key.Index))
            BrepImprintEdits.RecordEdgeSplits(Edits.Edges, parent, descendants);
        foreach (var (before, after) in edges)
            Edges[after.Index] = before.Index;
        foreach (var (before, after) in vertices)
            Vertices[after.Index] = before.Index;
    }
}
