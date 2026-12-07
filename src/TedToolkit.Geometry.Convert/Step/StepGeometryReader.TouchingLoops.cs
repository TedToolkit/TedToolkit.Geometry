// Adapts touching bound assembly in solidcore-step/src/assembly.rs::face_pcurves. See NOTICE.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private static FaceRecord JoinTouchingFaceLoops(FaceRecord face, List<LoopRecord> loops, int[] boundaries, int outer,
        double?[] areas, StepFaceTopology topology, Vector2d scale, ulong faceId, StepImportTrace? trace)
    {
        if (boundaries.Length < 2)
            return face;

        var starts = new int?[boundaries.Length][];
        var sound = new bool[boundaries.Length];
        for (var i = 0; i < boundaries.Length; i++)
        {
            var loop = loops[boundaries[i]];
            starts[i] = loop.Trims.Select(trim => trim.Edge is int edge
                ? (trim.IsReversed ? topology.Edges[edge].EndVertex : topology.Edges[edge].StartVertex)
                : null).ToArray();
            sound[i] = i == outer ? areas[i] > 0 : areas[i] < 0;
        }

        if (face.Surface is { } spline)
            scale = new(spline.KnotsU[^(spline.DegreeU + 1)] - spline.KnotsU[spline.DegreeU],
                spline.KnotsV[^(spline.DegreeV + 1)] - spline.KnotsV[spline.DegreeV]);
        var plan = TouchingStepLoops.Plan(starts, outer, sound, SamePlace);
        if (trace is not null && plan.UnjoinedVertices.Length > 0)
            trace.NoteUnjoinedLoops(faceId, topology.Vertex(plan.UnjoinedVertices[0]).Point);
        if (plan.Walks.Count == 0)
            return face;

        var removed = new HashSet<int>();
        foreach (var walk in plan.Walks)
        {
            var trims = new TrimRecord[walk.Trims.Length];
            for (var i = 0; i < trims.Length; i++)
            {
                var use = walk.Trims[i];
                var index = boundaries[use.Loop];
                trims[i] = loops[index].Trims[use.Trim];
                if (use.Loop != walk.RetainedLoop)
                    removed.Add(index);
            }
            loops[boundaries[walk.RetainedLoop]] = new([.. trims]);
        }
        if (trace is not null)
            trace.JoinedLoopCount += removed.Count;

        // These loops are the last entries appended for the current face.
        var first = face.Loops.Min();
        var kept = face.Loops.Where(index => !removed.Contains(index)).Select(index => loops[index]).ToArray();
        loops.RemoveRange(first, loops.Count - first);
        loops.AddRange(kept);
        return face with { Loops = [.. Enumerable.Range(first, kept.Length)] };

        bool SamePlace(StepLoopPosition first, StepLoopPosition second)
        {
            var a = Start(loops[boundaries[first.Loop]].Trims[first.Trim]);
            var b = Start(loops[boundaries[second.Loop]].Trims[second.Trim]);
            return Math.Abs(a.X - b.X) < .5 * scale.X && Math.Abs(a.Y - b.Y) < .5 * scale.Y;
        }

        static Point2d Start(TrimRecord trim)
        {
            var curve = UvCurveConverter.ToKernel((UvCurveRecord)trim.ParameterCurve);
            return trim.IsReversed
                ? curve.Evaluate(trim.ParameterInterval?.End ?? curve.DomainEnd, SplineKnotSide.Left)
                : curve.Evaluate(trim.ParameterInterval?.Start ?? curve.DomainStart);
        }
    }
}
