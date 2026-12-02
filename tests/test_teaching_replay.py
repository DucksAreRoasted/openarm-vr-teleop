"""Offline trajectory rejection, interpolation and replay command constraints."""
from pathlib import Path
import csv
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "script"))
from replay_teaching import resolve_source


class TeachingReplayTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        cls.directory = Path(cls.temp.name)
        source = cls.directory / "replay.cpp"
        cls.binary = cls.directory / "replay"
        source.write_text(r'''
#include <controller/replay_path_clock.hpp>
#include <cassert>
int main(int argc,char** argv) {
    TeachingTrajectory trajectory;
    if(argc>2 && std::string(argv[2])=="events") {
        GripperEvents jaw;
        using Initial = GripperEvents::Initial;
        auto feed = [&](double t, double q) { jaw.observe(t,q,Initial::Open,-.98,.62); };
        // Manual open is respected even if the first encoder value looks closed.
        for (int i=0; i<20; ++i) feed(.01*i, .7);
        feed(.20, -.5); // Isolated opening spike must not create a false closing event.
        for (int i=21; i<40; ++i) feed(.01*i, .7);
        assert(jaw.events.size()==1);
        // Close relatively, without crossing an absolute threshold.
        for (int i=40; i<60; ++i) feed(.01*i, .83);
        assert(jaw.events.size()==2 && std::abs(jaw.events.back().time-.4)<1e-9);
        assert(jaw.sample(.39).position==-.98);
        assert(jaw.sample(.55).velocity>0 && jaw.sample(.55).velocity<=1);
        const double before_open=jaw.sample(.6).position;
        for (int i=60; i<80; ++i) feed(.01*i, .69);
        assert(jaw.events.size()==3 && jaw.sample(.6).position==before_open);
        assert(jaw.sample(4).position==-.98);
        for (double target : {.2, .7}) {
            GripperEvents ambiguous;
            for (int i=0; i<50; ++i)
                ambiguous.observe(.01*i, i<20 ? .4 : target, Initial::Auto, 0, .044);
            assert(ambiguous.initial_between && ambiguous.events.size()==2);
            assert(std::abs(ambiguous.sample(.19).position-.4*.044)<1e-10);
            assert(ambiguous.events.back().grip == (target>.4));
            assert(ambiguous.sample(4).position == (target>.4 ? .044 : 0));
        }
        return 0;
    }
    if(argc>2 && std::string(argv[2])=="path") {
        trajectory.load(argv[1]);
        auto path = trajectory.timing_path(.0026);
        ReplayPathClock clock(path,1.);
        assert(clock.duration()>path.duration());
        ReplayPathClock recorded(path,.25,true);
        assert(recorded.duration()==path.duration()*4);
        assert(std::abs(recorded.sample(path,1.2).time-.3)<1e-12);
        assert(recorded.at(recorded.duration()).rate==0);
        bool rejected=false;
        try { ReplayPathClock too_fast(path,1.,true); }
        catch (const std::runtime_error&) { rejected=true; }
        assert(rejected);
        for (size_t i=0; i<trajectory.size(); ++i) {
            const auto& frame=trajectory.knot(i);
            auto fit=path.sample(frame.time);
            for(size_t j=0;j<16;++j) if(j%8!=7)
                assert(std::abs(frame.position[j]-fit.position[j])<=.002601);
        }
        TeachingTrajectory::Pose oldv{}, lower{}, upper{};
        lower.fill(-10); upper.fill(10);
        TeachingReplayReference reference(path.sample(0).position,lower,upper);
        for (double sign : {-1.,1.}) {
            assert(ReplayPathClock::stopping_lead(3,0,sign,0,sign)==0);
            assert(ReplayPathClock::stopping_lead(3,0,2*sign,0,sign)>.24);
        }
        double last_time=0, peak=0, peak_accel=0;
        for(double elapsed=.001; elapsed<clock.duration()+.001; elapsed+=.001) {
            auto goal=clock.sample(path,elapsed);
            assert(goal.time>=last_time && goal.time<=path.duration());
            const auto source=path.sample(goal.time);
            reference.follow_path(goal,reference.position(),oldv,.001);
            for(size_t j=0;j<16;++j) if(j%8!=7) {
                assert(reference.position()[j]==goal.position[j]);
                // The shared smoothing window has mean absolute offset 16.17 ms.
                assert(std::abs(goal.position[j]-source.position[j]) <=
                       .01617*replay_recording_speed_limit(j%8)+1e-7);
                assert(std::abs(goal.velocity[j])<=replay_recording_speed_limit(j%8)+1e-7);
                assert(std::abs(oldv[j])-std::abs(goal.velocity[j]) <=
                       .001*ReplayPathClock::braking_limit(j)*ReplayPathClock::planned_fraction+1e-6);
                if (j==3) {
                    // The artificial elbow trajectory turns at 0 and 5 rad.
                    const double remaining=goal.velocity[j]>=0 ? 5-goal.position[j] : goal.position[j];
                    assert(goal.velocity[j]*goal.velocity[j] <= 2*ReplayPathClock::braking_limit(j)*remaining+1e-6);
                }

            }
            peak_accel=std::max(peak_accel,std::abs(goal.velocity[3]-oldv[3])/.001);
            peak=std::max(peak,std::abs(goal.velocity[3]));
            last_time=goal.time;
            oldv=goal.velocity;
        }
        assert(clock.sample(path,0).position==path.sample(0).position);
        assert(clock.sample(path,clock.duration()).position==path.sample(path.duration()).position);
        assert(peak_accel>6.0); // fast reversal exceeds the former J4 budget
        assert(peak>.9*replay_recording_speed_limit(3));
        return 0;
    }
    if(argc>2 && std::string(argv[2])=="rounding") {
        trajectory.load(argv[1]);
        TeachingTrajectory::Pose lo,hi;lo.fill(-2);hi.fill(2);
        lo[0]=3e-7;hi[0]=.2-3e-7;
        assert(trajectory.validate_limits(lo,hi)==2);
        assert(trajectory.sample(0).position[0]==lo[0]);
        assert(trajectory.sample(2).position[0]==hi[0]);
        assert(trajectory.sample(1).position[0]>=lo[0]);
        assert(trajectory.sample(1).position[0]<=hi[0]);
        for(bool lower:{false,true}) {
            trajectory.load(argv[1]);lo[0]=lower ? .02 : -2;hi[0]=lower ? 2 : .2-.02;
            bool rejected=false;
            try {trajectory.validate_limits(lo,hi);} catch(const std::exception&) {rejected=true;}
            assert(rejected);
        }
        return 0;
    }
    if(argc>2 && std::string(argv[2])=="gripper") {
        trajectory.load(argv[1]);
        assert(trajectory.convert_grippers(false, false) == 4);
        assert(std::abs(trajectory.sample(0).position[7] + .98) < 1e-9);
        assert(std::abs(trajectory.sample(0).position[15] - .62) < 1e-9);
        TeachingTrajectory wild;
        wild.load(argv[3]);
        bool rejected = false;
        try { wild.convert_grippers(false, false); } catch (const std::exception&) { rejected = true; }
        assert(rejected);
        return 0;
    }
    if(argc>2) {
        try { trajectory.load(argv[1]); } catch(const std::exception&) { return 0; }
        return 1;
    }
    trajectory.load(argv[1]);
    assert(trajectory.size()==2 && trajectory.duration()==2);
    auto middle=trajectory.sample(1);
    assert(std::abs(middle.position[0]-.1)<1e-9);
    assert(std::abs(middle.velocity[0]-.15)<1e-9); // cubic, end slopes 0; recorded dq=999 is ignored
    assert(trajectory.sample(2).velocity[0]==0);
    trajectory.convert_grippers(false,true);
    assert(std::abs(trajectory.sample(0).position[7]-(.18/1.6*.044))<1e-9);
    TeachingTrajectory::Pose lo,hi; lo.fill(-2);hi.fill(2);
    for(size_t i:{7u,15u}) {lo[i]=0;hi[i]=.044;}
    trajectory.validate_limits(lo,hi);
    bool rejected=false;
    hi[0]=.05;
    try {trajectory.validate_limits(lo,hi);} catch(const std::exception&) {rejected=true;}
    assert(rejected);hi[0]=2;
    auto measured=trajectory.sample(0).position;
    TeachingTrajectory::Pose oldv{};
    TeachingReplayReference reference(measured,lo,hi);
    for(int n=0;n<1000;++n) {
        auto goal=trajectory.sample(std::min(2.,n*.005));
        reference.step(goal,measured,oldv,.005,false);
        for(size_t i=0;i<16;++i) if(i%8!=7) {
            assert(std::abs(reference.velocity()[i])<=.6+1e-9);
            assert(std::abs(reference.velocity()[i]-oldv[i])<=.006+1e-9);
        }
        measured=reference.position();oldv=reference.velocity();
    }
    assert(std::abs(measured[0]-.2)<1e-4);

}
''')
        subprocess.run(["c++", "-std=c++17", "-I", str(ROOT / "src"), str(source), "-o", str(cls.binary)], check=True)

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def write_csv(self, name="good.csv", count=16, times=(10, 12)):
        path = self.directory / name
        with path.open("w", newline="") as handle:
            writer = csv.writer(handle)
            writer.writerow(["time"] + [field for i in range(count) for field in (f"q{i}", f"dq{i}", f"tau{i}")])
            for frame, instant in enumerate(times):
                row = [instant]
                for i in range(count):
                    q = -.8 if i%8==7 else 1.5 if i%8==3 else .2*frame if i==0 else 0
                    row.extend((q,999,100))
                writer.writerow(row)
        return path

    def test_position_priority_shared_clock_and_fast_elbow(self):
        import math
        path = self.directory / "path.csv"
        with path.open("w",newline="") as handle:
            writer=csv.writer(handle)
            writer.writerow(["time"]+[f"{field}{i}" for i in range(16) for field in ("q","dq")])
            for k in range(401):
                t=k*.01
                q=2.5*(1-math.cos(t*math.pi))
                row=[t]
                for j in range(16):
                    row.extend((q if j==3 else -.05*q if j==9 else 0,0))
                writer.writerow(row)
        subprocess.run([str(self.binary),str(path),"path"],check=True)

    def test_gripper_events_debounce_override_and_seek(self):
        subprocess.run([str(self.binary), "-", "events"], check=True)

    def test_interpolation_units_and_command_limits(self):
        subprocess.run([str(self.binary), str(self.write_csv())], check=True)

    def test_gripper_overtravel_is_clamped_but_large_miss_rejected(self):
        def gripper_csv(name, left, right):
            path = self.directory / name
            with path.open("w", newline="") as handle:
                writer = csv.writer(handle)
                writer.writerow(["time"] + [field for i in range(16) for field in (f"q{i}", f"dq{i}", f"tau{i}")])
                for instant in (0, 1):
                    row = [instant]
                    for i in range(16):
                        q = left if i == 7 else right if i == 15 else 0
                        row.extend((q, 0, 0))
                    writer.writerow(row)
            return path
        near = gripper_csv("gripper_near.csv", -1.11524376, 0.65)
        far = gripper_csv("gripper_far.csv", -1.20, 0.0)
        subprocess.run([str(self.binary), str(near), "gripper", str(far)], check=True)

    def test_rounding_at_limits_is_clamped_but_larger_violations_rejected(self):
        path = self.write_csv("rounding.csv")
        original = path.read_bytes()
        subprocess.run([str(self.binary), str(path), "rounding"], check=True)
        self.assertEqual(path.read_bytes(), original)

    def test_reject_corrupt_trajectory(self):
        for label, times in (("duplicate",(0,0)), ("reversed",(2,1)), ("negative",(-1,1))):
            path = self.write_csv(label+".csv", times=times)
            subprocess.run([str(self.binary), str(path), "reject"], check=True)
        original = self.write_csv().read_text()
        for label, text in (("nan",original.replace("100", "nan", 1)),
                            ("truncated",original.rsplit(",",1)[0]),
                            ("bad_header",original.replace("q15", "q99"))):
            path = self.directory / (label+".csv")
            path.write_text(text)
            subprocess.run([str(self.binary), str(path), "reject"], check=True)

    def test_split_episode_and_invalid_row(self):
        episode = self.directory / "episode"
        for side in ("left", "right"):
            path = episode / f"real_teleop_split/{side}/real_teleop_{side}.csv"
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(self.write_csv(side+".csv", count=8, times=(0,2)).read_text())
        merged = resolve_source(episode, self.directory)
        with merged.open() as handle:
            self.assertEqual(len(next(csv.reader(handle))),49)
        left = episode / "real_teleop_split/left/real_teleop_left.csv"
        left.write_text(left.read_text().replace("100", "nan", 1))
        with self.assertRaises(ValueError):
            resolve_source(episode, self.directory)


if __name__ == "__main__":
    unittest.main()
