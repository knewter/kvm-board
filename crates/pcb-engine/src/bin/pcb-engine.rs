use pcb_engine::Orchestrator;
use pcb_world::SpatialWorld;

fn main() {
    let mut world = SpatialWorld::new();
    let mut orch = Orchestrator::new();
    let report = orch.run(&mut world).expect("phase 0 orchestrator ok");
    println!("pcb-engine phase 0: ran {} stages", report.stages_run);
}
