// Adapts drop_inner_slits and slit_path in solidcore-step/src/assembly/seams.rs. See NOTICE.

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private const int SlitSamples = 16;

    private static FaceBoundaryUse[]? ReadSlitPath(StepFaceBounds bounds)
    {
        if (bounds.Vertices.Count != 0 || bounds.Edges is not [var loop])
            return null;
        var start = FindSlitPathStart(loop);
        if (start < 0)
            return null;
        var path = new FaceBoundaryUse[loop.Length / 2];
        for (var i = 0; i < path.Length; i++)
            path[i] = loop[(start + i) % loop.Length];
        return path;
    }

    private static IEnumerable<FaceBoundaryUse> ReverseBoundaryUses(IEnumerable<FaceBoundaryUse> path) =>
        path.Reverse().Select(use => use with { IsReversed = !use.IsReversed });

    private static IEnumerable<Point3d> SampleSlitEdge(SurfaceBoundaryEdge edge)
    {
        for (var i = 0; i <= SlitSamples; i++)
        {
            var parameter = edge.Interval.Evaluate(i / (double)SlitSamples);
            yield return edge.Curve.Evaluate(parameter, i == SlitSamples ? SplineKnotSide.Left : SplineKnotSide.Right);
        }
    }

    private static void DropInnerSlits(StepFaceTopology topology, IEnumerable<StepFaceBounds> bounds)
    {
        var faces = bounds.ToArray();
        var uses = new int[topology.Edges.Count];
        foreach (var use in faces.SelectMany(face => face.Edges).SelectMany(loop => loop))
            uses[use.Edge]++;

        var dropped = false;
        foreach (var face in faces)
        {
            var slits = new List<int>();
            for (var i = face.HasOuterEdge ? 1 : 0; i < face.Edges.Count; i++)
            {
                var loop = face.Edges[i];
                if (loop.All(use => uses[use.Edge] == 2) && FindSlitPathStart(loop) >= 0)
                    slits.Add(i);
            }
            // A slit can describe an open chart of a whole closed surface.
            if (slits.Count == face.Edges.Count && face.Vertices.Count == 0)
                continue;
            for (var i = slits.Count - 1; i >= 0; i--)
            {
                var index = slits[i];
                foreach (var use in face.Edges[index])
                    uses[use.Edge]--;
                face.Edges.RemoveAt(index);
                dropped = true;
            }
        }

        if (dropped)
        {
            topology.CompactEdges([.. faces.SelectMany(face => face.Edges)], uses, []);
            topology.CompactVertices(faces.SelectMany(face => face.Vertices));
        }
    }

    private static int FindSlitPathStart(FaceBoundaryUse[] loop)
    {
        if (!IsSeamLoop(loop))
            return -1;

        var count = loop.Length;
        var start = 0;
        while (start < count && loop[start].Edge != loop[(start + count - 1) % count].Edge)
            start++;
        if (start == count)
            return -1;

        // Read both sides from the turnaround, so the authored start can be anywhere on the slit.
        for (var i = 0; i < count / 2; i++)
        {
            var forward = loop[(start + i) % count];
            var backward = loop[(start + count - 1 - i) % count];
            if (forward.Edge != backward.Edge || forward.IsReversed == backward.IsReversed)
                return -1;
        }
        return start;
    }
}
