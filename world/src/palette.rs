use edge_core::snow::Snowpack;
// PHYSICS REVIEW
pub fn stuben() -> Snowpack {
    Snowpack::mossner("Stuben", 0.670e9)
}
pub fn preset(name: &str) -> Option<Snowpack> {
    Some(match name {
        "stuben" => stuben(),
        "groomed" => Snowpack::groomed(),
        "hard_piste" => Snowpack::hard_piste(),
        "soft_piste" => Snowpack::soft_piste(),
        "federolf_soft" => Snowpack::federolf_soft(),
        "federolf_average" => Snowpack::federolf_average(),
        "federolf_hard" => Snowpack::federolf_hard(),
        "new_snow_10" => Snowpack::new_snow_10(),
        _ => return None,
    })
}
