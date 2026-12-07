namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class HealingRegionCases(Brep body, IReadOnlyDictionary<BrepFaceUse, (int Region, bool Outer)> shellTags)
{
    internal Brep Body { get; } = body;

    internal static HealingRegionCases Create(string name, double[] before)
    {
        if (name == "no-regions")
            return new(new([], [], [], [], [], []), new Dictionary<BrepFaceUse, (int, bool)>());

        var source = CreateGeometry(name);
        var outer = source.GetOuterShells();
        var canonical = OrderRegions(source, outer, name);
        var shells = source.Shells.ToArray();
        var regions = new BrepRegion[canonical.Length];
        var tags = new Dictionary<BrepFaceUse, (int Region, bool Outer)>();
        for (var index = 0; index < regions.Length; index++)
        {
            var at = index * 5;
            var tag = (int)before[at];
            var original = canonical[tag];
            var exterior = before[at + 1] == 1;
            var isVoid = before[at + 2] == 1;
            var enclosingPosition = (int)before[at + 4] - 1;
            var members = source.GetRegion(original).Shells.ToArray();
            if (enclosingPosition >= 0 && outer.TryGetValue(original, out var enclosing))
            {
                var from = Array.IndexOf(members, enclosing);
                (members[from], members[enclosingPosition]) = (members[enclosingPosition], members[from]);
            }
            regions[index] = new(exterior, members, isVoid);
            foreach (var id in members)
            {
                var shell = shells[id.Index];
                shells[id.Index] = new(new(index), shell.Faces.ToArray(), shell.WireEdges.ToArray(), shell.Vertex);
                foreach (var side in shell.Faces)
                    tags.Add(side, (tag, outer.TryGetValue(original, out var enclosingShell) && enclosingShell == id));
            }
        }
        var radial = Enumerable.Range(0, source.Edges.Length).Select(i => source.GetRadialEdgeUses(new(i)).ToArray()).ToArray();
        var working = new Brep(source.Vertices.ToArray(), source.Edges.ToArray(), source.Loops.ToArray(), source.Faces.ToArray(), shells,
            regions, radial, tolerance: source.Tolerance).ReanchorAuthoredRadialUses(default);
        return new(working, tags);
    }

    internal double[] ReadRegions(Brep snapshot)
    {
        var values = new List<double>();
        for (var i = 0; i < snapshot.Regions.Length; i++)
        {
            var region = snapshot.Regions[i];
            var role = region.Shells.IsEmpty ? i : shellTags[snapshot.GetShell(region.Shells[0]).Faces[0]].Region;
            var enclosingPosition = 0;
            for (var index = 0; index < region.Shells.Length; index++)
            {
                var shell = snapshot.GetShell(region.Shells[index]);
                if (shellTags[shell.Faces[0]].Outer)
                    enclosingPosition = index + 1;
            }
            values.AddRange([role, region.IsExterior ? 1 : 0, region.IsVoid ? 1 : 0, region.Shells.Length, enclosingPosition]);
        }
        return values.ToArray();
    }

    internal static Brep CreateGeometry(string name)
    {
        if (name == "two-empty-regions")
            return new([], [], [], [], [], [new(true, []), new(false, [])]);
        if (name is "sheet" or "unmarked-sheet" or "nested-sheet")
            return BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 2);
        if (name == "cylinder")
            return BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 4);
        if (name is "multi-void" or "multi-solid" or "nested-cavity" or "nested-island")
        {
            var outer = BrepPrimitives.CreateBox(Frame3d.Identity, 12, 12, 12);
            var inner = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(4, 4, 4)), 2, 2, 2);
            var cavity = Brep.Boolean(outer, inner, BrepBooleanOperation.Difference);
            if (name == "nested-cavity")
                return cavity;
            var island = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(4.5, 4.5, 4.5)), 1, 1, 1);
            return Brep.Boolean(cavity, island, BrepBooleanOperation.Union);
        }
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        if (name != "nested-disjoint")
            return box;
        var second = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(5, 0, 0)), 2, 3, 4);
        return Brep.Boolean(box, second, BrepBooleanOperation.Union);
    }

    private static BrepRegionId[] OrderRegions(Brep body, IReadOnlyDictionary<BrepRegionId, BrepShellId> outer, string name)
    {
        var order = Enumerable.Range(0, body.Regions.Length).Select(i => new BrepRegionId(i)).ToArray();
        if (name is not ("multi-void" or "multi-solid" or "nested-cavity" or "nested-island"))
            return order;
        for (var i = 1; i < order.Length; i++)
        {
            var parent = order[i - 1];
            var shells = body.GetRegion(parent).Shells.ToArray();
            var inner = shells.Single(shell => !outer.TryGetValue(parent, out var enclosing) || enclosing != shell);
            order[i] = body.GetShell(body.GetMatedShells(inner).Single()).Region;
        }
        return order;
    }
}
