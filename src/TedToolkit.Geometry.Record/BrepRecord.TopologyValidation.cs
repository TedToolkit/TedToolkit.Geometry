// Shell and loop incidence follows SolidCore's solidcore-record/src/brep/topology.rs.

namespace TedToolkit.Geometry.Record;

public sealed partial record BrepRecord
{
    /// <summary>Validates a complete B-rep's loop connectivity and its face, shell, and region incidence.</summary>
    /// <remarks>Each oriented trim must follow its predecessor at the same vertex and return to the start.
    /// A closed face shell separates two regions and encloses one. Its sides can be stored separately
    /// when they carry distinct attached wires. Each bounded region lists its outer shell first.
    /// Managed sheets can store both opposite face sides in the same open shell.
    /// This check concerns topology. It does not evaluate trim geometry or test spatial containment.</remarks>
    /// <exception cref="ArgumentException">The record has invalid structure, incomplete boundaries, or inconsistent incidence.</exception>
    public void ValidateTopology() => ValidateTopology(requireMatchingTrimParameters: false);

    /// <summary>Validates complete topology and optionally requires matching edge and pcurve intervals.</summary>
    /// <param name="requireMatchingTrimParameters">Whether each edge-linked trim must use the edge's parameter limits,
    /// within the relative roundoff allowed by SolidCore's portable topology.</param>
    /// <exception cref="ArgumentException">The record fails structure, incidence, or requested parameter interval checks.</exception>
    public void ValidateTopology(bool requireMatchingTrimParameters)
    {
        ValidateStructure();
        if (Regions.Length == 1 && Regions[0].IsExterior && Shells.IsEmpty && Faces.IsEmpty && Loops.IsEmpty && Edges.IsEmpty && Vertices.IsEmpty)
            return;
        Require(Regions.Any(region => region.IsExterior) && !Shells.IsEmpty, "A complete B-rep requires an exterior region and at least one shell.");
        Require(Edges.All(edge => edge.StartVertex.HasValue && edge.EndVertex.HasValue && edge.Start < edge.End),
            "A complete edge requires both endpoint vertices and a nonempty interval.");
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

        ValidateLoops(requireMatchingTrimParameters);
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
        }
        Require(faceSides.All(sides => sides != 0), "Each face must belong to a shell.");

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

    private void ValidateLoops(bool requireMatchingTrimParameters)
    {
        foreach (var face in Faces)
        {
            Require(!face.Loops.IsEmpty && Loops[face.Loops[0]].Trims.Any(trim => trim.Edge.HasValue),
                "A face requires an outer edge loop.");
            foreach (var index in face.Loops)
            {
                var loop = Loops[index];
                if (loop.Vertex.HasValue)
                    continue;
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
                    Require(previousEnd is null || previousEnd == start, "Successive loop trims must share an endpoint.");
                    first ??= start;
                    previousEnd = end;
                }
                Require(previousEnd == first, "A loop must close at its first vertex.");
            }
        }
    }
}
