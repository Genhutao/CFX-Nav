using System;
using Cfx;

class Game {
    static void Main() {
        using (var click = new NavGrid(64,32,NavFlags.QueryOnly))
        using (var query = new NavGrid.Query(2048)) {
            click.Build(new byte[2048],new uint[0]);
            uint cost;
            if (click.FindPath(query,0,650,null,out cost)!=11 || cost!=140)
                throw new Exception("Unexpected query-only path");
            click.BeginQuery(query,0,650);
            if (click.PumpQuery(query,2)) throw new Exception("Query finished too early");
            while (!click.PumpQuery(query,2)) {}
            if (click.QueryResult(query,null,out cost)!=11 || cost!=140)
                throw new Exception("Unexpected staged path");
            click.Patch(new NavEdit[]{new NavEdit(650,1)});
            try {
                click.QueryResult(query,null,out cost);
                throw new Exception("Stale path returned");
            } catch (NavException error) {
                if (error.Code!=NavGrid.Stale) throw;
            }
            if (click.FindPath(query,0,650,null,out cost)!=0 || click.Stats.Version!=2)
                throw new Exception("Query-only patch missing");
        }
        using (var routes = new NavGrid(64,32)) {
            routes.ReserveUpdates(1,1);
            routes.BeginBuild(new uint[]{63});
            var chunk = new byte[512];
            for (uint first=0;first<2048;first+=512) routes.WriteTiles(first,chunk);
            while (!routes.Pump(256)) {
                if (routes.Next(0)!=NavGrid.None) throw new Exception("Incomplete first map exposed");
            }
            var cells = new uint[]{0,64,1024};
            var codes = new byte[cells.Length];
            routes.DirectionCodes(cells,codes);
            var version = routes.Stats.Version;
            byte original = codes[0];
            cells[1] = NavGrid.None;
            routes.UpdateCodes(new NavMove[]{new NavMove(1,cells[1])},codes);
            if (codes[0] != original || codes[1] != 4) throw new Exception("Wrong slot update");
            routes.BeginUpdate(new NavEdit[]{new NavEdit(30,1)});
            while (!routes.Pump(256)) {
                if (routes.Next(30) == NavGrid.None) throw new Exception("Partial map exposed");
            }
            if (routes.Next(30) != NavGrid.None) throw new Exception("Missing edit");
            if (routes.Stats.Version != version) routes.DirectionCodes(cells,codes);
            if (codes[1] != 4 || codes[2] == 4) throw new Exception("Wrong full refresh");
            using (var query = new NavGrid.Query(2048)) {
                uint cost;
                var path = new uint[32];
                if (routes.FindPath(query,0,650,path,out cost)!=11 || cost!=140 || path[10]!=650)
                    throw new Exception("Unexpected individual path");
            }
        }
        using (var grid = new NavGrid(64,32,NavFlags.Default,8)) {
            var tiles = new byte[64*32];
            grid.Build(tiles,new uint[]{63,2047});
            grid.Congestion(0.075,0.25);
            var actors = new uint[]{0,64,1024};
            var dirs = new NavPoint[actors.Length];
            var preview = new NavPoint[512];
            var density = new float[actors.Length];
            if (grid.Path(0,null) != 64) throw new Exception("Unexpected path");
            grid.SpawnUniform(1000000,20);
            for (int frame=0;frame<60;++frame) {
                if (frame == 20) grid.Patch(new NavEdit[]{new NavEdit(30,1)});
                grid.Directions(actors,dirs);
                grid.NextBatch(actors,actors);
                grid.Step(0.0625);
            }
            grid.Density(actors,density);
            int n = grid.Sample(preview);
            NavMetrics stats = grid.Stats;
            if (stats.Ticks != 60 || stats.Version != 2 || n != 512 || grid.Next(30) != NavGrid.None ||
                actors[0] == 0 || stats.Spawned != 1000000 || Math.Abs(stats.Remaining + stats.Arrived - stats.Spawned)>0.001)
                throw new Exception("Unexpected native result");
            Console.WriteLine("{0} ticks, {1} samples, first actor at {2}",stats.Ticks,n,actors[0]);
        }
    }
}
