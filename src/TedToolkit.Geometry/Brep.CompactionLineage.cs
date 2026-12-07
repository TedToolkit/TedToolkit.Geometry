// Carries the explicit index relations while compacting topology. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed class CompactionLineage(int faceCount, int edgeCount)
    {
        private readonly int[] _faces = Enumerable.Range(0, faceCount).ToArray();
        private readonly int[] _edges = Enumerable.Range(0, edgeCount).ToArray();

        public void Apply(RedundantTopologyEdit edit)
        {
            if (!edit.HasExactLineage)
                throw new NotSupportedException("This topology edit cannot report exact face and edge origins.");

            if (edit.MergeFaces is { } faces)
                for (var i = 0; i < _faces.Length; i++)
                {
                    var index = _faces[i] == faces.Source.Index ? faces.Target.Index : _faces[i];
                    _faces[i] = index > faces.Source.Index ? index - 1 : index;
                }

            for (var i = 0; i < _edges.Length; i++)
            {
                var index = _edges[i];
                if (edit.MergeEdges is { } edges && index == edges.Source.Index)
                    index = edges.Target.Index;
                _edges[i] = edit.Edges.TryGetValue(new(index), out var mapped) ? mapped.Index : -1;
            }
        }

        public (int[][] Faces, int[][] Edges) Read(Brep result) =>
            (Invert(_faces, result._faces.Length), Invert(_edges, result._edges.Length));

        private static int[][] Invert(int[] maps, int count)
        {
            var sources = new List<int>?[count];
            for (var i = 0; i < maps.Length; i++)
                if (maps[i] >= 0)
                    (sources[maps[i]] ??= []).Add(i);
            return Array.ConvertAll(sources, entries => entries?.ToArray() ?? []);
        }
    }
}
