// Carries the face and rail identities through round removal and rebuild in SolidCore's offset/offset_faces.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private void ReadFollowedPlanarOrigins(Brep result, Brep displaced, BrepEdgeRound[] rebuilt,
        List<FollowedPlanarRound> rounds, RoundSupport[] displacedSupports, SupportOffsetLineage displacedLineage,
        List<int> originalSides, Point3d origin, double tolerance, double matching, SupportOffsetLineage lineage,
        CancellationToken cancellationToken)
    {
        var faces = new int[result._faces.Length];
        Array.Fill(faces, -1);
        for (var i = 0; i < faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (result.ReadRoundPlane(new(i), origin, tolerance) is not { } support)
                continue;
            var offsetFace = FindRoundSide(displacedSupports, support, matching);
            faces[i] = OriginalSide(offsetFace);
        }

        var pending = Enumerable.Range(0, faces.Length).Where(i => faces[i] < 0).ToArray();
        for (var i = 0; i < rebuilt.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var sides = displaced.GetRadialEdgeUses(rebuilt[i].Edge);
            var a = OriginalSide(sides[0].Face);
            var b = OriginalSide(sides[1].Face);
            // The two continued tangent sides identify the corresponding round.
            var matches = pending.Where(face => faces[face] < 0 && HasBothSides(new(face), a, b)).ToArray();
            if (matches.Length != 1)
                throw new NotSupportedException("A rebuilt round needs a unique pair of continued planar sides.");
            faces[matches[0]] = rounds[i].SourceFace;
        }
        if (faces.Any(face => face < 0))
            throw new NotSupportedException("The rebuilt box contains a face without an original support.");

        var originalEdges = Enumerable.Range(0, _edges.Length).ToLookup(i => RoundEdgeSides(new(i)), i => i);
        var edges = new int[result._edges.Length][];
        for (var i = 0; i < edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var ancestors = originalEdges[result.RoundEdgeSides(new(i), faces)].ToArray();
            if (ancestors.Length != 1)
                throw new NotSupportedException("A followed round edge needs a unique original edge on its two sides.");
            edges[i] = ancestors;
        }
        lineage.Set(Array.ConvertAll(faces, face => new[] { face }), edges);

        int OriginalSide(BrepFaceId side) => originalSides[displacedLineage.Faces![side.Index].Single()];

        bool HasBothSides(BrepFaceId face, int first, int second)
        {
            var adjacent = result.GetFaceEdgeIds(face).SelectMany(edge => result.GetRadialEdgeUses(edge).ToArray())
                .Select(use => faces[use.Face.Index]).ToHashSet();
            return adjacent.Contains(first) && adjacent.Contains(second);
        }
    }

    private void ReadFollowedRingOrigins(BrepFaceId oldRound, Brep result, BrepFaceId round, SupportOffsetLineage lineage,
        CancellationToken cancellationToken)
    {
        // Ring removal copies the other faces in order. Reinsertion appends the rebuilt round.
        var faces = Enumerable.Range(0, _faces.Length).Where(i => i != oldRound.Index).Append(oldRound.Index).ToArray();
        var omitted = GetFaceEdgeIds(oldRound).ToHashSet();
        var oldRims = omitted.ToLookup(edge => RoundEdgeSides(edge), edge => edge.Index);
        var surviving = Enumerable.Range(0, _edges.Length).Where(i => !omitted.Contains(new(i))).ToArray();
        var edges = new int[result._edges.Length][];
        // Removal puts the sharp joint first. Insertion reuses that slot for one rim and appends the other rim and seam.
        for (var i = 0; i < surviving.Length; i++)
            edges[i + 1] = [surviving[i]];
        foreach (var edge in result.GetFaceEdgeIds(round))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var pair = result.RoundEdgeSides(edge, faces);
            var origins = oldRims[pair].ToArray();
            if (origins.Length != 1 && pair != (oldRound.Index, oldRound.Index))
                throw new NotSupportedException("The rebuilt toroidal rim needs a unique original rim on the same support.");
            edges[edge.Index] = origins;
        }
        lineage.Set(Array.ConvertAll(faces, face => new[] { face }), edges);
    }

    private (int First, int Second) RoundEdgeSides(BrepEdgeId edge, int[]? through = null)
    {
        var radial = GetRadialEdgeUses(edge);
        if (radial.Length != 2)
            throw new NotSupportedException("A followed round requires two incident uses on every tracked edge.");
        var a = through is null ? radial[0].Face.Index : through[radial[0].Face.Index];
        var b = through is null ? radial[1].Face.Index : through[radial[1].Face.Index];
        return (Math.Min(a, b), Math.Max(a, b));
    }
}
