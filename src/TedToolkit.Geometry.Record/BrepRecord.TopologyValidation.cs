// Shell and loop incidence follows SolidCore's solidcore-record/src/brep/topology.rs.

namespace TedToolkit.Geometry.Record;

public sealed partial record BrepRecord
{
    /// <summary>Validates a complete B-rep's loop connectivity and its face, shell, and region incidence.</summary>
    /// <remarks>Each oriented trim must follow its predecessor at the same vertex and return to the start.
    /// A closed face shell separates two regions and encloses one. Its sides can be stored separately
    /// when they carry distinct attached wires. Each bounded region lists its outer shell first.
    /// Each loop is referenced once by a face boundary.
    /// Each edge is referenced by a face loop or a shell's wire list.
    /// Each vertex is referenced by an edge, a face loop or a point shell.
    /// Managed sheets can store both opposite face sides in the same open shell.
    /// This check concerns topology. It does not evaluate trim geometry or test spatial containment.</remarks>
    /// <exception cref="ArgumentException">The record has invalid structure, incomplete boundaries, or inconsistent incidence.</exception>
    public void ValidateTopology() => ValidateTopology(requireMatchingTrimParameters: false);

    /// <summary>Validates complete topology and optionally requires matching edge and pcurve intervals.</summary>
    /// <param name="requireMatchingTrimParameters">Whether each edge-linked trim must use the edge's parameter limits,
    /// within the relative roundoff allowed by SolidCore's portable topology.</param>
    /// <exception cref="ArgumentException">The record fails structure, incidence, or requested parameter interval checks.</exception>
    public void ValidateTopology(bool requireMatchingTrimParameters) =>
        ValidateTopologyCore(requireMatchingTrimParameters, validateEntityOwnership: true);

    /// <summary>Checks the incidence that permits inferring the other side of an open face during permissive conversion.</summary>
    internal void ValidateTopologyForImplicitOpenSheetSides() =>
        ValidateTopologyCore(requireMatchingTrimParameters: false, validateEntityOwnership: false);

    private void ValidateTopologyCore(bool requireMatchingTrimParameters, bool validateEntityOwnership)
    {
        ValidateStructure();
        if (Regions.Length == 1 && Regions[0].IsExterior && Shells.IsEmpty && Faces.IsEmpty && Loops.IsEmpty && Edges.IsEmpty && Vertices.IsEmpty)
            return;
        Require(Regions.Any(region => region.IsExterior) && !Shells.IsEmpty, "A complete B-rep requires an exterior region and at least one shell.");
        var attachedVertices = validateEntityOwnership ? new bool[Vertices.Length] : null;
        foreach (var edge in Edges)
        {
            var start = edge.StartVertex;
            var end = edge.EndVertex;
            Require(start.HasValue && end.HasValue && edge.Start < edge.End,
                "A complete edge requires both endpoint vertices and a nonempty interval.");
            if (attachedVertices is not null)
            {
                attachedVertices[start.Value] = true;
                attachedVertices[end.Value] = true;
            }
        }
        var membership = new int[Shells.Length];
        var outer = new int[Shells.Length];
        var lastRegion = new int[Shells.Length];
        var reversed = new bool[Shells.Length];
        for (var regionIndex = 0; regionIndex < Regions.Length; regionIndex++)
        {
            var region = Regions[regionIndex];
            Require(region.IsExterior || !region.Shells.IsEmpty, "A bounded region requires an outer shell.");
            for (var position = 0; position < region.Shells.Length; position++)
            {
                var use = region.Shells[position];
                var shell = use.Shell;
                Require(lastRegion[shell] != regionIndex + 1, "A shell cannot be listed twice in one region.");
                lastRegion[shell] = regionIndex + 1;
                reversed[shell] = use.IsReversed;
                membership[shell]++;
                if (!region.IsExterior && position == 0)
                    outer[shell]++;
            }
        }

        ValidateLoops(requireMatchingTrimParameters, attachedVertices);
        var singleSides = new int[checked(2 * Faces.Length)];
        for (var shell = 0; shell < Shells.Length; shell++)
            if (membership[shell] == 1)
                foreach (var side in Shells[shell].Faces)
                {
                    var index = SideIndex(side, reversed[shell]);
                    singleSides[index] = singleSides[index] == 0 ? shell + 1 : -1;
                }
        var faceSides = new int[Faces.Length];
        var seenFace = new int[Faces.Length];
        var seenEdge = new int[Edges.Length];
        var edgeCount = new int[Edges.Length];
        var shellEdges = new List<int>();
        for (var shellIndex = 0; shellIndex < Shells.Length; shellIndex++)
        {
            var shell = Shells[shellIndex];
            Require(!shell.Faces.IsEmpty || !shell.WireEdges.IsEmpty || shell.Vertex.HasValue, "A shell must contain topology.");
            if (attachedVertices is not null && shell.Vertex is int vertex)
                attachedVertices[vertex] = true;
            shellEdges.Clear();
            var repeatedFace = false;
            foreach (var side in shell.Faces)
            {
                var bit = side.IsReversed ? 2 : 1;
                Require((faceSides[side.Face] & bit) == 0, "Each face side may appear only once.");
                faceSides[side.Face] |= bit;
                if (seenFace[side.Face] == shellIndex + 1)
                {
                    repeatedFace = true;
                    continue;
                }
                seenFace[side.Face] = shellIndex + 1;
                foreach (var loop in Faces[side.Face].Loops)
                    foreach (var trim in Loops[loop].Trims)
                        if (trim.Edge is int edge)
                        {
                            if (seenEdge[edge] != shellIndex + 1)
                            {
                                seenEdge[edge] = shellIndex + 1;
                                edgeCount[edge] = 0;
                                shellEdges.Add(edge);
                            }
                            edgeCount[edge]++;
                        }
            }
            var closed = shellEdges.Count != 0 && shellEdges.All(edge => edgeCount[edge] >= 2);
            if (closed)
                Require(!repeatedFace && (membership[shellIndex] == 2 && outer[shellIndex] == 1 ||
                        membership[shellIndex] == 1 && HasOppositeShell(shellIndex)),
                    "A closed shell must separate two regions, enclose one, and list each face once.");
            else
                Require(membership[shellIndex] == 1 && outer[shellIndex] == 0,
                    "An open or lower-dimensional shell belongs to one region without enclosing it.");
            if (validateEntityOwnership)
                foreach (var wire in shell.WireEdges)
                    seenEdge[wire] = shellIndex + 1;
        }
        Require(faceSides.All(sides => sides != 0), "Each face must belong to a shell.");
        if (attachedVertices is null)
            return;
        var unownedEdge = Array.IndexOf(seenEdge, 0);
        if (unownedEdge >= 0)
            throw new ArgumentException($"Edge {unownedEdge} has no topological owner.");
        var unownedVertex = Array.IndexOf(attachedVertices, false);
        if (unownedVertex >= 0)
            throw new ArgumentException($"Vertex {unownedVertex} has no topological owner.");

        bool HasOppositeShell(int shellIndex)
        {
            var shell = Shells[shellIndex];
            var opposite = singleSides[SideIndex(shell.Faces[0], !reversed[shellIndex])] - 1;
            if (opposite < 0 || opposite == shellIndex || lastRegion[opposite] == lastRegion[shellIndex] ||
                outer[opposite] + outer[shellIndex] != 1 || Shells[opposite].Faces.Length != shell.Faces.Length)
                return false;
            foreach (var side in shell.Faces)
                if (singleSides[SideIndex(side, reversed[shellIndex])] != shellIndex + 1 ||
                    singleSides[SideIndex(side, !reversed[shellIndex])] != opposite + 1)
                    return false;
            return true;
        }

        static int SideIndex(FaceUseRecord side, bool reverseShell) => 2 * side.Face + (side.IsReversed ^ reverseShell ? 1 : 0);
    }

    private void ValidateLoops(bool requireMatchingTrimParameters, bool[]? attachedVertices)
    {
        var attachedLoops = attachedVertices is not null ? new bool[Loops.Length] : null;
        foreach (var face in Faces)
        {
            Require(!face.Loops.IsEmpty && Loops[face.Loops[0]].Trims.Any(trim => trim.Edge.HasValue),
                "A face requires an outer edge loop.");
            foreach (var index in face.Loops)
            {
                if (attachedLoops is not null)
                {
                    if (attachedLoops[index])
                        throw new ArgumentException($"Loop {index} is referenced by more than one face boundary entry.");
                    attachedLoops[index] = true;
                }
                var loop = Loops[index];
                if (loop.Vertex is int vertex)
                {
                    if (attachedVertices is not null)
                        attachedVertices[vertex] = true;
                    continue;
                }
                int? first = null, previousEnd = null;
                foreach (var trim in loop.Trims)
                {
                    var start = trim.SingularVertex;
                    var end = start;
                    if (trim.Edge is int edge)
                    {
                        var definition = Edges[edge];
                        if (requireMatchingTrimParameters)
                            ValidateMatchedTrimInterval(trim, definition);
                        start = trim.IsReversed ? definition.EndVertex : definition.StartVertex;
                        end = trim.IsReversed ? definition.StartVertex : definition.EndVertex;
                    }
                    else if (attachedVertices is not null)
                        attachedVertices[trim.SingularVertex!.Value] = true;
                    Require(previousEnd is null || previousEnd == start, "Successive loop trims must share an endpoint.");
                    first ??= start;
                    previousEnd = end;
                }
                Require(previousEnd == first, "A loop must close at its first vertex.");
            }
        }
        if (attachedLoops is null)
            return;
        var unownedLoop = Array.IndexOf(attachedLoops, false);
        if (unownedLoop >= 0)
            throw new ArgumentException($"Loop {unownedLoop} has no topological owner.");
    }
}
