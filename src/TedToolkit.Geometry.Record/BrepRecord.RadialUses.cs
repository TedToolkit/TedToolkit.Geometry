using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

public sealed partial record BrepRecord
{
    private void ValidateRadialUses()
    {
        var walked = WalkRadialUses();
        for (var index = 0; index < Edges.Length; index++)
        {
            if (Edges[index].Uses is not { } supplied)
                continue;
            var expected = walked[index];
            Require(!supplied.IsDefault && supplied.Length == (expected?.Count ?? 0),
                "The radial list must name every occurrence of the edge.");
            if (expected is null)
                continue;
            Require(supplied[0] == expected[0], "The radial list must start with the edge's primary occurrence.");
            var remaining = expected.ToHashSet();
            foreach (var use in supplied)
                Require(remaining.Remove(use), "The radial list contains a repeated or invalid occurrence.");
        }
    }

    internal BrepRecord ReanchorRadialUses()
    {
        if (!Edges.Any(edge => edge.Uses.HasValue))
            return this;
        var walked = WalkRadialUses();
        var edges = Edges.ToBuilder();
        for (var index = 0; index < edges.Count; index++)
        {
            if (edges[index].Uses is not { Length: > 1 } cycle)
                continue;
            var first = cycle.IndexOf(walked[index]![0]);
            if (first == 0)
                continue;
            var uses = ImmutableArray.CreateBuilder<EdgeUseReferenceRecord>(cycle.Length);
            for (var i = 0; i < cycle.Length; i++)
                uses.Add(cycle[(first + i) % cycle.Length]);
            edges[index] = edges[index] with { Uses = uses.MoveToImmutable() };
        }
        return this with { Edges = edges.MoveToImmutable() };
    }

    private List<EdgeUseReferenceRecord>?[] WalkRadialUses()
    {
        var walked = new List<EdgeUseReferenceRecord>?[Edges.Length];
        var visited = new bool[Faces.Length];
        foreach (var region in Regions)
            foreach (var shell in region.Shells)
                foreach (var face in Shells[shell.Shell].Faces)
                    Visit(face.Face, face.IsReversed ^ shell.IsReversed);
        for (var index = 0; index < Faces.Length; index++)
            Visit(index, Faces[index].FirstSideIsReversed);

        return walked;

        void Visit(int faceId, bool reverse)
        {
            if (visited[faceId])
                return;
            visited[faceId] = true;
            var loops = Faces[faceId].Loops;
            for (var loop = 0; loop < loops.Length; loop++)
            {
                var trims = Loops[loops[loop]].Trims;
                for (var i = 0; i < trims.Length; i++)
                {
                    var position = reverse ? trims.Length - 1 - i : i;
                    var trim = trims[position];
                    if (trim.Edge is int edge && Edges[edge].Uses.HasValue)
                        (walked[edge] ??= []).Add(new(faceId, loop, position, trim.IsReversed));
                }
            }
        }
    }
}
