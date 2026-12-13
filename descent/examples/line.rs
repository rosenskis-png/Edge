use edge_descent::Run;
fn main(){
    let mut run=Run::start().unwrap();
    let t=std::time::Instant::now();
    for i in 0..37 {
        let (edge,rotary)=match i {
            0..=3 => (0.,0.),
            4..=8 => (0.7,0.),
            9..=12 => (0.,0.),
            13..=20 => (-0.7,0.),
            21..=24 => (0.,1.),
            _ => (0.8,1.),
        };
        run.tick(188,edge,rotary,0.).unwrap();
        let f=run.frame;
        println!("t {:.2} x {:.1} y {:.1} v {:.2} course {:.1} edge {:.1} slip {:.1} load {:.1} twist {:.2} z {:.3}",f[0],f[11],f[12],f[8],f[9],f[3],f[10],f[7],f[36],f[19]);
        assert_eq!(f[27],0., "rolled at {i}");
        match i {
            8 => assert!(f[9]>15. && f[10].abs()<6.),
            12 => assert!(f[10].abs()<5.),
            20 => assert!(f[9]< -15. && f[10].abs()<6.),
            24 => assert!(f[10]>45. && f[8]>8.),
            31 => assert!(f[8]<11.),
            36 => assert!(f[8]<5.),
            _ => {}
        }
    }
    println!("wall {:.2}s",t.elapsed().as_secs_f64());
}
