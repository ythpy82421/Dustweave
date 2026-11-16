using BD2Daily.Live;

static class FieldAvoidanceCases
{
    public static void Run(List<string> cases)
    {
        void Check(bool condition,string name){if(!condition)throw new Exception(name);cases.Add(name);}
        static FieldPoint P(double x,double z,double y=0)=>new(x,y,z);
        static FieldPoint[] Line(FieldPoint a,FieldPoint b)=>[a,b];
        static FieldPoint? Ground(FieldPoint p)=>p;
        var random=new Random(8741);
        for(int i=0;i<140;i++)
        {
            double angle=random.NextDouble()*2*Math.PI,radius=.55+random.NextDouble()*1.5,span=radius+2+random.NextDouble()*5;
            var center=P(random.NextDouble()*10-5,random.NextDouble()*10-5);
            var vector=P(Math.Cos(angle)*span,Math.Sin(angle)*span);
            var start=center-vector;var goal=center+vector;
            FieldExclusion[] hazards=[new(){Id=i,Center=center,Radius=radius}];
            var plan=FieldAvoidancePlanner.Plan(start,goal,hazards,Line,Ground);
            Check(plan.Found&&FieldAvoidancePlanner.Clear(plan.Points,hazards)&&plan.Queries<=256&&
                FieldPoint.Distance(plan.Points[^1],goal)<1e-6&&plan.Length<2*span+4*radius,
                "elite detour preserves reachable goal and short safe path "+i);
            Check(!plan.Direct,"crossing an exclusion still requires the avoidance controller "+i);
            var straight=FieldAvoidancePlanner.Plan(start,goal,[new(){Center=center+P(0,0,5),Radius=radius}],Line,Ground);
            Check(straight.Found&&straight.Queries==1&&Math.Abs(straight.Length-2*span)<1e-6,"other floor does not cause elite detour "+i);
        }
        for(int i=0;i<80;i++)
        {
            double speed=1+i*.11,offset=1+i*.04,t=offset/speed;
            Check(FieldAvoidancePlanner.Crossing(P(-offset,0),P(speed,0),P(0,-offset),P(0,speed),.8,1,t+.1),"predict crossing cart "+i);
            Check(!FieldAvoidancePlanner.Crossing(P(-offset,0),P(speed,0),P(0,-offset,4),P(0,speed),.8,1,t+.1),"cart on different floor is ignored "+i);
            Check(!FieldAvoidancePlanner.Crossing(P(-offset,0),P(-speed,0),P(0,-offset),P(0,-speed),.4,1,t),"diverging cart does not cause yielding "+i);
        }
        FieldExclusion[] h=[new(){Center=P(0,0),Radius=1}];
        Check(FieldAvoidancePlanner.Clear([P(.5,0),P(2,0)],h),"outward escape allowed from moving contact margin");
        Check(!FieldAvoidancePlanner.Clear([P(.5,0),P(-2,0)],h),"escape cannot pass through monster");
        Check(!FieldAvoidancePlanner.Plan(P(-3,0),P(0,0),h,Line,Ground).Found,"occupied endpoint distinguished from inaccessible map");
        Check(!FieldAvoidancePlanner.Plan(P(-3,0),P(3,0),h,(a,b)=>[a,P(0,0)],Ground).Found,"incomplete native path cannot masquerade as arrival");
        var blocked=FieldAvoidancePlanner.Plan(P(-3,0),P(3,0),h,Line,_=>null);
        Check(!blocked.Found&&blocked.Reason=="local_detour_unavailable","unprojectable local ring is explicit without banning map");
        var budget=FieldAvoidancePlanner.Plan(P(-3,0),P(3,0),h,Line,Ground,1);
        Check(!budget.Found&&budget.Queries==1&&budget.Reason=="query_budget","detour search has bounded work");
        Check(FieldAvoidancePlanner.Crossing(P(0,0,3),P(0,0,-3),P(0,0),P(0,0),1,1,1),"vertical overlap interval considered for ramps");
        Check(!FieldAvoidancePlanner.Crossing(P(0,0),P(0,0),P(0,0),P(0,0),double.NaN,1,1),"invalid cart radius rejected");
        Check(FieldAvoidancePlanner.Plan(P(0,0),P(10,0),[],Line,Ground).Queries==1,"safe map retains native path with one query");
        // A gate elsewhere in town must not turn every native bend into a stop.
        FieldPoint[] BentPath(FieldPoint a,FieldPoint b)=>[a,P(3,0),P(3,8),P(9,8),b];
        var bent=FieldAvoidancePlanner.Plan(P(0,0),P(10,10),[new(){Center=P(15,15),Radius=2}],BentPath,Ground);
        Check(bent.Found&&bent.Direct&&bent.Points.Length==5&&bent.Queries==1,
            "native multi-corner route is continuous when all static gate volumes are clear");
        var blockedBend=FieldAvoidancePlanner.Plan(P(0,0),P(10,10),[new(){Center=P(3,4),Radius=1}],BentPath,_=>null);
        Check(!blockedBend.Found&&!blockedBend.Direct,"direct walking never skips an actual gate on a bent path");
        // A rotated doorway's world AABB must not become an even larger circle:
        // that circle blocks a parallel corridor which the true box never meets.
        var doorway=new FieldExclusion{Center=P(0,0),HalfWidth=.875,HalfDepth=.875,Angle=Math.PI/4,Radius=.34};
        var corridor=FieldAvoidancePlanner.Plan(P(-4,-1.8),P(4,-1.8),[doorway],Line,_=>null);
        Check(corridor.Found&&corridor.Direct&&corridor.Queries==1,"rotated gate preserves the adjacent narrow corridor");
        Check(!FieldAvoidancePlanner.Plan(P(-4,-1.8),P(4,-1.8),[new(){Center=P(0,0),Radius=2.09}],Line,_=>null).Found,
            "legacy circumscribed gate circle reproduces false unreachable corridor");
        for(int i=0;i<100;i++)
        {
            double angle=random.NextDouble()*Math.PI*2,width=.4+random.NextDouble()*2,depth=.4+random.NextDouble()*3;
            var box=new FieldExclusion{Center=P(3,-2),HalfWidth=width,HalfDepth=depth,Angle=angle,Radius=.34};
            FieldPoint At(double x,double z)=>box.Center+P(x*Math.Cos(angle)-z*Math.Sin(angle),x*Math.Sin(angle)+z*Math.Cos(angle));
            Check(!FieldAvoidancePlanner.Clear([At(-width-2,0),At(width+2,0)],[box]),"gate crossing blocked at arbitrary rotation "+i);
            Check(FieldAvoidancePlanner.Clear([At(-width-2,depth+.35),At(width+2,depth+.35)],[box]),"gate margin preserves clear parallel walk "+i);
            Check(!FieldAvoidancePlanner.Clear([At(-width-2,depth+.33),At(width+2,depth+.33)],[box]),"character clearance blocks grazing gate contact "+i);
            Check(FieldAvoidancePlanner.Clear([At(width+.2,0),At(width+2,0)],[box]),"arrival margin allows outward escape "+i);
            Check(!FieldAvoidancePlanner.Clear([At(width+.2,0),At(-width-2,0)],[box]),"arrival margin never allows crossing through gate "+i);
            Check(!FieldAvoidancePlanner.Plan(At(-width-2,0),At(0,0),[box],Line,Ground).Found,"gate endpoint rejected "+i);
            var around=FieldAvoidancePlanner.Plan(At(-width-2,0),At(width+2,0),[box],Line,Ground);
            Check(around.Found&&!around.Direct&&around.Queries<=256&&FieldAvoidancePlanner.Clear(around.Points,[box]),"gate detour resolves without crossing trigger "+i);
        }
        var rect=new FieldExclusion{Center=P(0,0),HalfWidth=1,HalfDepth=1,Radius=.3};
        Check(!FieldAvoidancePlanner.Clear([P(2,0),P(0,0),P(2,2)],[rect]),"bent native path cannot tunnel into gate");
        Check(!FieldAvoidancePlanner.Clear([P(1.1,0),P(2,0),P(1.1,0)],[rect]),"escaped route cannot reenter gate");
        Check(!FieldAvoidancePlanner.Clear([P(1.1,0),P(1.2,0)],[rect]),"route cannot finish inside arrival margin");
        Check(!FieldAvoidancePlanner.Plan(P(-4,0),P(4,0),[new(){Center=P(0,0),Radius=.3,HalfWidth=1,HalfDepth=0}],Line,Ground).Found,
            "malformed rectangle does not silently become a smaller circle");
        // Two local hazards on opposite sides of a long wall. Euclidean A*
        // repeatedly expands the wrong side; native distances include the gap.
        FieldPoint[] WallRoute(FieldPoint a,FieldPoint b)=>a.X<5!=b.X<5
            ? [a,P(a.X,30),P(b.X,30),b] : [a,b];
        FieldExclusion[] wallHazards=[new(){Center=P(0,10),Radius=.9},new(){Center=P(10,15),Radius=.9}];
        foreach(var ends in new[]{(P(0,0),P(10,0)),(P(10,0),P(0,0))})
        {
            var detour=FieldAvoidancePlanner.Plan(ends.Item1,ends.Item2,wallHazards,WallRoute,Ground);
            Check(detour.Found&&detour.Queries<=256&&FieldAvoidancePlanner.Clear(detour.Points,wallHazards),"native-distance search resolves multiple hazards across a long wall");
        }
    }
}
