using System;
using System.Collections.Generic;
using System.Linq;

namespace BD2Daily.Live {
 // Geometry shared by the native pilot and offline experiments. No game writes,
 // monster classification, talent decisions or global map exclusions live here.
 public struct FieldPoint {
  public double X,Y,Z;
  public FieldPoint(double x,double y,double z){X=x;Y=y;Z=z;}
  public static FieldPoint operator +(FieldPoint a,FieldPoint b){return new FieldPoint(a.X+b.X,a.Y+b.Y,a.Z+b.Z);}
  public static FieldPoint operator -(FieldPoint a,FieldPoint b){return new FieldPoint(a.X-b.X,a.Y-b.Y,a.Z-b.Z);}
  public static FieldPoint operator *(FieldPoint a,double b){return new FieldPoint(a.X*b,a.Y*b,a.Z*b);}
  public double Squared {get{return X*X+Y*Y+Z*Z;}}
  public static double Dot(FieldPoint a,FieldPoint b){return a.X*b.X+a.Y*b.Y+a.Z*b.Z;}
  public static double Distance(FieldPoint a,FieldPoint b){return Math.Sqrt((a-b).Squared);}
  public bool Finite {get{return !double.IsNaN(X)&&!double.IsNaN(Y)&&!double.IsNaN(Z)&&!double.IsInfinity(X)&&!double.IsInfinity(Y)&&!double.IsInfinity(Z);}}
 }
 public sealed class FieldExclusion {
  public int Id;
  public FieldPoint Center;
  public double Radius;
  // Optional yaw-oriented gate rectangle. Radius is the character clearance;
  // circular monster exclusions retain the original three-dimensional rule.
  public double HalfWidth,HalfDepth,Angle;
  public bool Box {get{return HalfWidth>0&&HalfDepth>0;}}
 }
 public sealed class FieldAvoidancePlan {
  public FieldPoint[] Points=new FieldPoint[0];
  public string Reason="";
  public int Queries;
  public double Length;
  // A checked native route already clears every exclusion. Its polygon
  // corners describe geometry, not separate destinations for SetMoveNav.
  public bool Direct;
  public bool Found {get{return Points.Length>0;}}
 }
 public sealed class FieldMovingObstacle {
  public FieldPoint Position,Velocity;
  public double Radius,HalfHeight;
 }
 public static class FieldAvoidancePlanner {
  static double Clamp(double x,double a,double b){return Math.Max(a,Math.Min(b,x));}
  static bool Finite(double x){return !double.IsNaN(x)&&!double.IsInfinity(x);}
  static bool Valid(FieldExclusion h){return h!=null&&h.Center.Finite&&Finite(h.Radius)&&h.Radius>0
   &&Finite(h.HalfWidth)&&Finite(h.HalfDepth)&&Finite(h.Angle)
   &&(h.HalfWidth==0&&h.HalfDepth==0||h.Box);}
  static FieldPoint Local(FieldExclusion h,FieldPoint p){var d=p-h.Center;double c=Math.Cos(h.Angle),s=Math.Sin(h.Angle);return new FieldPoint(d.X*c+d.Z*s,d.Y,-d.X*s+d.Z*c);}
  static FieldPoint World(FieldExclusion h,double x,double z){double c=Math.Cos(h.Angle),s=Math.Sin(h.Angle);return h.Center+new FieldPoint(x*c-z*s,0,x*s+z*c);}
  public static bool Contains(FieldExclusion h,FieldPoint p){
   if(!h.Box)return FieldPoint.Distance(p,h.Center)<h.Radius-1e-6;
   var q=Local(h,p);return Math.Abs(q.X)<h.HalfWidth+h.Radius-1e-6&&Math.Abs(q.Z)<h.HalfDepth+h.Radius-1e-6;
  }
  static bool Slab(double p,double delta,double half,ref double from,ref double to){
   if(Math.Abs(delta)<1e-12)return Math.Abs(p)<half;
   double a=(-half-p)/delta,b=(half-p)/delta;from=Math.Max(from,Math.Min(a,b));to=Math.Min(to,Math.Max(a,b));return from<to;
  }
  static bool BoxClear(FieldPoint[] path,FieldExclusion h,bool escape){
   double x=h.HalfWidth+h.Radius,z=h.HalfDepth+h.Radius;
   for(int i=1;i<path.Length;i++){
    var a=Local(h,path[i-1]);var b=Local(h,path[i]);var d=b-a;double from=0,to=1;
    if(!Slab(a.X,d.X,x-1e-6,ref from,ref to)||!Slab(a.Z,d.Z,z-1e-6,ref from,ref to))continue;
    double sx=Math.Abs(a.X)-x,sz=Math.Abs(a.Z)-z;
    // A convex box permits escape along a nearest face, never through its
    // centre to the far side. Check every native corner, not just endpoints.
    bool outward=(sx>=sz-1e-8&&(a.X==0?Math.Abs(d.X):Math.Sign(a.X)*d.X)>1e-8)
     ||(sz>=sx-1e-8&&(a.Z==0?Math.Abs(d.Z):Math.Sign(a.Z)*d.Z)>1e-8);
    if(escape&&Contains(h,path[i-1])&&outward&&Math.Max(Math.Abs(b.X)-x,Math.Abs(b.Z)-z)>Math.Max(sx,sz)+1e-8)continue;
    return false;
   }
   return !Contains(h,path[path.Length-1]);
  }
  public static double SegmentDistance(FieldPoint a,FieldPoint b,FieldPoint point){
   var d=b-a;double n=d.Squared;return FieldPoint.Distance(point,a+d*(n<=1e-12?0:Clamp(FieldPoint.Dot(point-a,d)/n,0,1)));
  }
  public static bool Clear(FieldPoint[] path,IEnumerable<FieldExclusion> exclusions,bool escape=true){
   if(path==null||path.Length==0||path.Any(p=>!p.Finite))return false;
   foreach(var hazard in exclusions){
    if(!Valid(hazard))return false;
    if(hazard.Box){if(!BoxClear(path,hazard,escape))return false;continue;}
    double start=FieldPoint.Distance(path[0],hazard.Center);
    for(int i=1;i<path.Length;i++){
     if(SegmentDistance(path[i-1],path[i],hazard.Center)>=hazard.Radius-1e-6)continue;
     // Replanning may begin inside a moving monster's margin. Permit only an
     // outward escape, never a crossing through it or an inward first step.
     double next=FieldPoint.Distance(path[i],hazard.Center);
     if(escape&&start<hazard.Radius&&next>start+1e-6&&FieldPoint.Dot(path[i-1]-hazard.Center,path[i]-path[i-1])>=-1e-8){start=next;continue;}
     return false;
    }
    if(FieldPoint.Distance(path[path.Length-1],hazard.Center)<hazard.Radius-1e-6)return false;
   }
   return true;
  }
  public static double Length(FieldPoint[] points){double value=0;for(int i=1;i<points.Length;i++)value+=FieldPoint.Distance(points[i-1],points[i]);return value;}
  public static bool MotionClear(FieldPoint[] path,double speed,FieldMovingObstacle[] obstacles,double horizon){
   if(path==null||path.Length==0||speed<=0||double.IsNaN(speed)||double.IsInfinity(speed)||path.Any(p=>!p.Finite))return false;
   double elapsed=0;var point=path[0];
   for(int i=1;i<path.Length&&elapsed<horizon;i++){
    double length=FieldPoint.Distance(point,path[i]);if(length<1e-8){point=path[i];continue;}
    double duration=Math.Min(length/speed,horizon-elapsed);var velocity=(path[i]-point)*(speed/length);
    foreach(var o in obstacles)if(Crossing(point,velocity,o.Position+o.Velocity*elapsed,o.Velocity,o.Radius,o.HalfHeight,duration))return false;
    point=point+velocity*duration;elapsed+=duration;
   }
   foreach(var o in obstacles)if(Crossing(point,new FieldPoint(),o.Position+o.Velocity*elapsed,o.Velocity,o.Radius,o.HalfHeight,Math.Max(0,horizon-elapsed)))return false;
   return true;
  }
  public static FieldAvoidancePlan Plan(FieldPoint start,FieldPoint goal,FieldExclusion[] hazards,
    Func<FieldPoint,FieldPoint,FieldPoint[]> nativePath,Func<FieldPoint,FieldPoint?> project,int maxQueries=256){
   var answer=new FieldAvoidancePlan();
   if(!start.Finite||!goal.Finite||hazards==null||maxQueries<1){answer.Reason="invalid_input";return answer;}
   if(hazards.Any(h=>!Valid(h))){answer.Reason="invalid_hazard";return answer;}
   foreach(var h in hazards)if(Contains(h,goal)){answer.Reason="goal_in_contact_zone";return answer;}
   var direct=nativePath(start,goal);answer.Queries++;
   if(direct==null||direct.Length==0||FieldPoint.Distance(direct[0],start)>.3||FieldPoint.Distance(direct[direct.Length-1],goal)>.3){answer.Reason="native_path_unavailable";return answer;}
   if(Clear(direct,hazards)){answer.Points=direct;answer.Length=Length(direct);answer.Direct=true;return answer;}
   var nodes=new List<FieldPoint>{start,goal};const int sides=16;
   // Ring chords clear the true contact margin. Candidate projection may bend
   // them around the actual terrain; every resulting native edge is rechecked.
   foreach(var h in hazards.OrderBy(h=>Enumerable.Range(1,Math.Max(0,direct.Length-1)).Select(i=>SegmentDistance(direct[i-1],direct[i],h.Center)).DefaultIfEmpty(FieldPoint.Distance(start,h.Center)).Min()).Take(8)){
    double radius=(h.Radius+.12)/Math.Cos(Math.PI/sides);
    for(int i=0;i<sides;i++){
     double a=2*Math.PI*i/sides;FieldPoint desired;
     if(h.Box){
      // Two rings of corners/edge midpoints follow the actual doorway shape.
      double margin=h.Radius+(i<8?.12:.45);int side=i%8;
      double bx=side==0||side==4?0:side<4?1:-1,bz=side==2||side==6?0:side<2||side>6?1:-1;
      desired=World(h,bx*(h.HalfWidth+margin),bz*(h.HalfDepth+margin));
     }else desired=new FieldPoint(h.Center.X+Math.Cos(a)*radius,h.Center.Y,h.Center.Z+Math.Sin(a)*radius);
     var p=project(desired);
     if(!p.HasValue||!p.Value.Finite||nodes.Any(n=>FieldPoint.Distance(n,p.Value)<.08)||hazards.Any(x=>Contains(x,p.Value)))continue;
     nodes.Add(p.Value);
    }
   }
   var cost=Enumerable.Repeat(double.PositiveInfinity,nodes.Count).ToArray();cost[0]=0;
   // Straight-line distance is a poor heuristic on maps with walls and long
   // corridors: it spends the whole budget exploring harmless ring points.
   // Reuse native paths as the obstacle-free lower bound, and cache each edge.
   var native=new Dictionary<int,FieldPoint[]>();native[1]=direct;
   var estimate=Enumerable.Repeat(double.NaN,nodes.Count).ToArray();estimate[0]=Length(direct);estimate[1]=0;
   Func<int,int,FieldPoint[]> edge=(a,b)=>{
    int key=a*nodes.Count+b;FieldPoint[] value;if(native.TryGetValue(key,out value))return value;
    if(answer.Queries>=maxQueries)return null;
    value=nativePath(nodes[a],nodes[b]);answer.Queries++;native[key]=value;return value;
   };
   Func<int,double> heuristic=n=>{
    if(!double.IsNaN(estimate[n]))return estimate[n];
    var path=edge(n,1);return estimate[n]=path!=null&&path.Length>1?Length(path):FieldPoint.Distance(nodes[n],goal);
   };
   var visited=new bool[nodes.Count];var parent=Enumerable.Repeat(-1,nodes.Count).ToArray();var legs=new FieldPoint[nodes.Count][];
   bool exhausted=false;
   for(int expand=0;expand<nodes.Count;expand++){
    int current=-1;double score=double.PositiveInfinity;
    for(int i=0;i<nodes.Count;i++)if(!visited[i]&&!double.IsPositiveInfinity(cost[i])&&cost[i]+heuristic(i)<score){current=i;score=cost[i]+heuristic(i);}
    if(current<0)break;
    if(current==1||exhausted&&parent[1]>=0){
     var chain=new List<int>();for(int n=1;n!=0;n=parent[n]){if(n<0){answer.Reason="invalid_parent";return answer;}chain.Add(n);}chain.Reverse();
     var result=new List<FieldPoint>{start};foreach(int n in chain)result.AddRange(legs[n].Skip(1));
     answer.Points=result.ToArray();answer.Length=cost[1];return answer;
    }
    visited[current]=true;
    foreach(int next in Enumerable.Range(1,nodes.Count-1).Where(i=>!visited[i]).OrderBy(i=>FieldPoint.Distance(nodes[current],nodes[i])+FieldPoint.Distance(nodes[i],goal))){
     if(cost[current]+FieldPoint.Distance(nodes[current],nodes[next])>=cost[next]-1e-8)continue;
     if(answer.Queries>=maxQueries&&!native.ContainsKey(current*nodes.Count+next)){exhausted=true;continue;}
     var path=edge(current,next);
     if(path==null||path.Length<2||FieldPoint.Distance(path[0],nodes[current])>.3||FieldPoint.Distance(path[path.Length-1],nodes[next])>.3||!Clear(path,hazards))continue;
     double distance=cost[current]+Length(path);if(distance>=cost[next]-1e-8)continue;
     cost[next]=distance;parent[next]=current;legs[next]=path;
    }
    if(exhausted&&parent[1]<0)break;
   }
   answer.Reason=exhausted?"query_budget":"local_detour_unavailable";return answer;
  }
  // Predict one crossing, not the union of the moving object's whole track.
  // Different floors never conflict. Negative time and non-finite data reject.
  public static bool Crossing(FieldPoint player,FieldPoint playerVelocity,FieldPoint obstacle,FieldPoint obstacleVelocity,double radius,double halfHeight,double horizon){
   if(!player.Finite||!playerVelocity.Finite||!obstacle.Finite||!obstacleVelocity.Finite||radius<=0||halfHeight<=0||horizon<0||double.IsNaN(horizon)||double.IsInfinity(horizon))return false;
   var relative=player-obstacle;var velocity=playerVelocity-obstacleVelocity;
   if(double.IsNaN(radius)||double.IsInfinity(radius)||double.IsNaN(halfHeight)||double.IsInfinity(halfHeight))return false;
   double from=0,to=horizon;
   if(Math.Abs(velocity.Y)<1e-12){if(Math.Abs(relative.Y)>=halfHeight)return false;}
   else {double a=(-halfHeight-relative.Y)/velocity.Y,b=(halfHeight-relative.Y)/velocity.Y;from=Math.Max(from,Math.Min(a,b));to=Math.Min(to,Math.Max(a,b));if(to<from)return false;}
   double planar=velocity.X*velocity.X+velocity.Z*velocity.Z;
   double t=planar<1e-12?from:Clamp(-(relative.X*velocity.X+relative.Z*velocity.Z)/planar,from,to);
   var near=relative+velocity*t;
   return Math.Abs(near.Y)<=halfHeight&&near.X*near.X+near.Z*near.Z<radius*radius;
  }
 }
}
