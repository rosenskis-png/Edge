//! Full edge, transition, opposite edge, braking. Each input is held for simulated time.
use edge_descent::Run;
fn main(){
    let mut run=Run::start().unwrap();
    let t=std::time::Instant::now();
    for i in 0..36 {
        let (edge,rotary)=match i {
            0..=8 => (0.,0.),
            9..=13 => (1.,0.),
            14..=20 => (-1.,0.),
            21..=23 => (0.,1.),
            _ => (0.70,1.),
        };
        while run.frame[0]<(i+1) as f64*0.25 {
            run.tick(6,edge,rotary,0.).unwrap();
            assert_eq!(run.frame[27],0., "rolled at {i}");
        }
        let f=run.frame;
        match i {
            13 => assert!(f[9]>35. && f[3]>55. && f[10].abs()<10.),
            20 => assert!(f[9]<0. && f[3]< -55. && f[10].abs()<10.),
            23 => assert!(f[10]>40. && f[8]>18.),
            35 => assert!(f[8]<8.),
            _ => (),
        }
        println!("t {:.2} x {:.1} y {:.1} v {:.2} course {:.1} edge {:.1} slip {:.1} load {:.1} twist {:.2} z {:.3}",f[0],f[11],f[12],f[8],f[9],f[3],f[10],f[7],f[36],f[19]);
    }
    println!("wall {:.2}s",t.elapsed().as_secs_f64());
}
