// =========================================================
// Asset Tracker para Velocipedes - Caixa & Suporte 3D
// Projeto Final de Curso (PFC)
// Autor: Eduardo Ferreira
// Versao 6.0 (Junho 2026): tampa deslizante, bracadeira reduzida,
//                          dentes da junta mais altos
// =========================================================
//
// Caixa parametrica para alojar um tracker de 85 x 40 x 20 mm
// (configuravel) com:
//
//   * Tampa DESLIZANTE numa calha fechada na parte superior
//     da caixa: a tampa entra pela face curta do +X e desliza
//     em -X ate encostar a parede traseira. Um unico parafuso
//     M3 lateral, na parede +Y (face longa) proximo do bordo
//     +X (junto a abertura por onde a tampa sai), enrosca
//     horizontalmente na face lateral da tampa, travando-a.
//
//   * Bracadeira reduzida: dimensoes proporcionais a caixa,
//     ate 32 mm de tubo. Orelhas dos parafusos M3 rasadas com
//     a face Y da caixa.
//
//   * Junta rotativa com dentes de 2.5 mm de altura (em vez
//     de 1.5 mm) para encaixe positivo e robusto.
//
// COMPONENTES IMPRESSOS (4 pecas):
//   * caixa                 (corpo com calha + dentes na base)
//   * tampa                 (placa rectangular deslizante)
//   * bracadeira_superior   (meia-cana superior + disco com dentes)
//   * bracadeira_inferior   (meia-cana inferior com porcas embebidas)
//
// HARDWARE NECESSARIO:
//   * 1 x parafuso M3 cabeca cilindrica (tampa), aprox. 10 mm
//   * 1 x parafuso M4 cabeca cilindrica (rotacao), aprox. 16 mm
//   * 2 x parafusos M3 + 2 x porcas sextavadas M3 (bracadeira)
//
// PARA ABRIR A CAIXA:
//   1) Desapertar o M3 lateral (+Y, junto ao bordo +X)
//   2) Deslizar a tampa em +X para a retirar pela frente
//   3) Aceder ao tracker
//
// PARA FECHAR:
//   1) Inserir a tampa pela frente (+X), deslizando em -X
//   2) Quando encosta a parede traseira, apertar o M3 lateral
//
// PARA TROCAR A ORIENTACAO DA CAIXA:
//   1) Abrir tampa e retirar o tracker
//   2) Com chave Allen, desapertar o M4 central
//   3) Levantar a caixa para libertar os dentes (~3 mm)
//   4) Rodar em multiplos de 15 graus
//   5) Pousar e apertar o M4
//   6) Voltar a por o tracker e fechar a tampa
//
// IMPRESSAO:
//   * caixa, tampa: face plana virada para o bed, sem suportes
//   * bracadeira_superior: orientacao natural; precisa SUPORTES
//     na concavidade do tubo
//   * bracadeira_inferior: face plana para baixo, sem suportes
//   * Material: PETG ou ASA, 3 perimetros, 30% enchimento
//
// =========================================================


// ---------------------------------------------------------
// PARAMETROS PRINCIPAIS
// ---------------------------------------------------------

/* [Peca a mostrar / exportar] */
peca = "conjunto"; // [conjunto, caixa, tampa, bracadeira_superior, bracadeira_inferior]

/* [Tracker - dimensoes externas (mm)] */
tracker_comp = 85;
tracker_larg = 40;
tracker_alt  = 20;

/* [Folga radial entre tracker e cavidade (mm)] */
folga_tracker = 0.15;

/* [Espessuras da caixa (mm)] */
parede   = 2.5;
fundo    = 6.0;

/* [Tampa deslizante] */
lid_thk        = 4.0;   // espessura da tampa
rail_w         = 2.5;   // quanto a calha excede a cavidade em Y
lid_folga      = 0.2;   // folga de deslize
rail_thk       = 2.0;   // altura dos rebordos por cima da tampa
rail_overhang  = 2.5;   // quanto os rebordos cobrem a tampa em Y

/* [Tolerancia geral de impressao (mm)] */
folga = 0.25;

/* [Parafuso lateral M3 (trava a tampa, parede +Y)] */
m3_lid_self_tap = 2.5;
m3_lid_passante = 3.4;
m3_lid_cab_d    = 5.7;
m3_lid_cab_h    = 3.0;
side_screw_x_off = 10;  // distancia desde o bordo +X ate ao eixo do parafuso

/* [Junta rotativa (caixa <-> bracadeira)] */
joint_d        = 35;
joint_n_dentes = 24;
joint_h_dente  = 2.5;   // aumentado de 1.5 para 2.5 mm
joint_r_in     = 6;
joint_boss_h   = 6;
m4_self_tap    = 3.3;
m4_passante    = 4.5;
m4_head_d      = 7.5;
m4_head_h      = 4.0;

/* [Bracadeira ao quadro - parafusos M3] */
clamp_x       = 40;    // reduzido de 60
tubo_d_max    = 32;    // reduzido de 36 (tubos tipicos de bicicleta)
clamp_espess  = 5;
m3_passante   = 3.4;
m3_cab_d      = 6.4;
m3_cab_h      = 3.0;
m3_porca      = 5.6;
m3_porca_alt  = 2.6;

/* [Visualizacao] */
explodir = true;
$fn = 64;


// ---------------------------------------------------------
// CALCULOS DERIVADOS
// ---------------------------------------------------------

// Cavidade do tracker
cav_comp = tracker_comp + 2*folga_tracker;   // 85.3 (X)
cav_larg = tracker_larg + 2*folga_tracker;   // 40.3 (Y)
cav_alt  = tracker_alt  + 2*folga_tracker;   // 20.3 (Z)

// Calha (mais larga que a cavidade em Y para que a tampa
// ultrapasse a parede da cavidade e seja retida por baixo)
channel_y = cav_larg + 2*rail_w;             // 45.3

// Abertura no topo (mais estreita que a calha, deixa os
// rebordos a cobrir os bordos da tampa por cima)
top_open_y = channel_y - 2*rail_overhang;    // 40.3 (= cav_larg)

// Tampa
lid_y = channel_y - 2*lid_folga;             // 44.9 (Y)
// X: da parede traseira (-cav_comp/2) ate ao bordo +X da caixa
lid_x = cav_comp/2 + (cav_comp/2 + parede) - lid_folga;
// = cav_comp + parede - lid_folga

// Caixa exterior
ext_comp = cav_comp + 2*parede;              // 90.3 (X)
ext_larg = channel_y + 2*parede;             // 50.3 (Y)
cav_top  = fundo + cav_alt;                  // 26.3 (topo da cavidade)
ext_alt  = cav_top + lid_thk + lid_folga + rail_thk;  // 32.0 (topo da caixa)

// Posicao do parafuso M3 lateral (parede +Y, junto ao bordo +X)
side_screw_z = cav_top + lid_thk/2;          // meio da espessura da tampa
side_screw_x = ext_comp/2 - side_screw_x_off; // junto ao bordo +X

// Posicao do mesmo parafuso em coordenadas locais da tampa
// (quando a tampa esta totalmente inserida, o seu centro X esta em
//  lid_center_x = -cav_comp/2 + lid_x/2 nas coordenadas da caixa)
lid_center_x_in_case = -cav_comp/2 + lid_x/2;
side_screw_x_local   = side_screw_x - lid_center_x_in_case;

// Bracadeira
raio_t      = tubo_d_max/2;                  // 16
ear_r       = m3_cab_d/2 + 1.5;              // 4.7
m3_y        = ext_larg/2 - ear_r;            // 20.45 (orelhas rasadas)
clamp_y     = 2*(m3_y + ear_r);              // 50.3 (= ext_larg)
clamp_top_h = clamp_espess + raio_t;         // 21 (5 + 16)

echo(str("Caixa exterior (LxWxH): ",
         ext_comp, " x ", ext_larg, " x ", ext_alt, " mm"));
echo(str("Cavidade interna: ",
         cav_comp, " x ", cav_larg, " x ", cav_alt, " mm"));
echo(str("Tampa: ", lid_x, " x ", lid_y, " x ", lid_thk, " mm"));
echo(str("Bracadeira: ", clamp_x, " x ", clamp_y,
         " mm (tubo ate ", tubo_d_max, " mm)"));
echo(str("Junta rotativa: ", joint_n_dentes, " dentes, altura ",
         joint_h_dente, " mm"));


// ---------------------------------------------------------
// HELPERS
// ---------------------------------------------------------

module shape_caixa(h, r = 3) {
    linear_extrude(height = h)
        offset(r = r) offset(delta = -r)
            square([ext_comp, ext_larg], center = true);
}

// Anel de dentes radiais (apontam para +Z, base em z=0)
module tooth_ring(r_in, r_out, h, n) {
    angle_step = 360 / n;
    half_angle = angle_step / 2;

    for (i = [0 : n - 1])
        rotate([0, 0, i * angle_step])
            hull() {
                linear_extrude(height = 0.01)
                    polygon(points = [
                        [r_in * cos(-half_angle), r_in * sin(-half_angle)],
                        [r_out * cos(-half_angle), r_out * sin(-half_angle)],
                        [r_out * cos(half_angle),  r_out * sin(half_angle)],
                        [r_in * cos(half_angle),   r_in * sin(half_angle)]
                    ]);
                translate([0, 0, h - 0.01])
                    linear_extrude(height = 0.01)
                        polygon(points = [
                            [r_in, -0.05],
                            [r_out, -0.05],
                            [r_out, 0.05],
                            [r_in, 0.05]
                        ]);
            }
}


// ---------------------------------------------------------
// MODULO: CAIXA (corpo + calha + dentes da junta)
// ---------------------------------------------------------

module caixa() {
    difference() {
        union() {
            shape_caixa(ext_alt);

            // dentes na base apontados para baixo (junta rotativa)
            rotate([180, 0, 0])
                rotate([0, 0, 360/joint_n_dentes/2])
                    tooth_ring(joint_r_in, joint_d/2,
                               joint_h_dente, joint_n_dentes);
        }

        // cavidade do tracker (zona inferior, fechada nos 4 lados em Y/X)
        translate([-cav_comp/2, -cav_larg/2, fundo])
            cube([cav_comp, cav_larg, cav_alt + 0.01]);

        // calha da tampa (mais larga em Y; estende-se ate ao bordo
        // +X da caixa criando a abertura por onde a tampa desliza)
        channel_z = lid_thk + lid_folga;  // altura da calha
        translate([-cav_comp/2, -channel_y/2, cav_top])
            cube([cav_comp + parede + 1, channel_y, channel_z + 0.01]);

        // abertura no topo (estreita o suficiente para deixar os
        // rebordos a reter a tampa por cima)
        translate([-cav_comp/2, -top_open_y/2, cav_top + channel_z])
            cube([cav_comp + parede + 1, top_open_y, rail_thk + 0.5]);
        // Nota: +parede+1 nas duas para atravessar a parede +X,
        // criando a abertura por onde a tampa entra.

        // parafuso M3 lateral na parede +Y, junto ao bordo +X
        // (proximo da ponta por onde a tampa sai)
        // escareado da cabeca na face +Y exterior
        translate([side_screw_x, ext_larg/2 + 0.1, side_screw_z])
            rotate([90, 0, 0])
                cylinder(d = m3_lid_cab_d + 0.4, h = m3_lid_cab_h + 0.2);
        // furo passante atraves da parede +Y
        translate([side_screw_x, ext_larg/2 + 0.1, side_screw_z])
            rotate([90, 0, 0])
                cylinder(d = m3_lid_passante, h = parede + 0.5);

        // furo M4 central (junta rotativa), passante na base
        translate([0, 0, -joint_h_dente - 0.1])
            cylinder(d = m4_passante,
                     h = fundo + joint_h_dente + 0.5);
        // escareado da cabeca M4 dentro da cavidade
        translate([0, 0, fundo - m4_head_h])
            cylinder(d = m4_head_d + 0.4, h = m4_head_h + 0.1);
    }
}


// ---------------------------------------------------------
// MODULO: TAMPA (placa rectangular deslizante)
// ---------------------------------------------------------
//
// A tampa e simplesmente uma placa que entra pela calha,
// pelo +X, e desliza ate encostar a parede traseira. Tem um
// furo auto-roscar M3 na face +Y (lateral), proximo do bordo
// +X, alinhado com o parafuso na parede +Y da caixa. Quando
// a tampa esta totalmente inserida, o parafuso pode ser
// apertado por essa parede e trava a tampa.
//
// Esta orientada com o eixo de deslize ao longo de X:
//   - face -X: encosta na parede traseira
//   - face +X: por onde a tampa entra/sai
//   - face +Y: contem o furo do parafuso lateral
//
// Para impressao a tampa fica deitada de barriga para baixo.
//

module tampa() {
    thread_in_lid = 8;  // profundidade da rosca M3 na tampa

    difference() {
        // placa principal
        translate([-lid_x/2, -lid_y/2, 0])
            cube([lid_x, lid_y, lid_thk]);

        // furo auto-roscar M3 na face +Y, perto do bordo +X
        translate([side_screw_x_local, lid_y/2 + 0.5, lid_thk/2])
            rotate([90, 0, 0])
                cylinder(d = m3_lid_self_tap, h = thread_in_lid + 0.5);
    }
}


// ---------------------------------------------------------
// HELPER: bloco da bracadeira
// ---------------------------------------------------------

module clamp_block() {
    hull() {
        translate([0, 0, clamp_top_h/2])
            cube([clamp_x, ext_larg, clamp_top_h], center = true);
        for (sy = [-1, 1])
            translate([0, sy*m3_y, 0])
                cylinder(r = ear_r, h = clamp_top_h);
    }
}


// ---------------------------------------------------------
// MODULO: BRACADEIRA SUPERIOR
// ---------------------------------------------------------

module bracadeira_superior() {
    difference() {
        union() {
            clamp_block();
            // boss da junta rotativa
            translate([0, 0, clamp_top_h])
                cylinder(d = joint_d, h = joint_boss_h);
            // dentes no topo do boss
            translate([0, 0, clamp_top_h + joint_boss_h])
                tooth_ring(joint_r_in, joint_d/2,
                           joint_h_dente, joint_n_dentes);
        }

        // concavidade do tubo (eixo X, corta por baixo)
        translate([0, 0, -0.01])
            rotate([0, 90, 0])
                cylinder(r = raio_t, h = clamp_x + 20, center = true);

        // furos passantes M3 (bracadeira ao tubo)
        for (sy = [-1, 1]) {
            translate([0, sy*m3_y, -0.1])
                cylinder(d = m3_passante, h = clamp_top_h + 0.2);
            translate([0, sy*m3_y, clamp_top_h - m3_cab_h])
                cylinder(d = m3_cab_d, h = m3_cab_h + 0.1);
        }

        // furo M4 auto-roscar (junta rotativa)
        translate([0, 0, raio_t])
            cylinder(d = m4_self_tap,
                     h = clamp_top_h + joint_boss_h
                         + joint_h_dente - raio_t + 0.1);
    }
}


// ---------------------------------------------------------
// MODULO: BRACADEIRA INFERIOR
// ---------------------------------------------------------

module bracadeira_inferior() {
    difference() {
        clamp_block();
        translate([0, 0, clamp_top_h + 0.01])
            rotate([0, 90, 0])
                cylinder(r = raio_t, h = clamp_x + 20, center = true);
        for (sy = [-1, 1]) {
            translate([0, sy*m3_y, -0.1])
                cylinder(d = m3_passante, h = clamp_top_h + 0.2);
            translate([0, sy*m3_y, -0.01])
                cylinder($fn = 6, d = m3_porca/cos(30), h = m3_porca_alt);
        }
    }
}


// ---------------------------------------------------------
// RENDER
// ---------------------------------------------------------

if (peca == "caixa") {
    caixa();
}
else if (peca == "tampa") {
    tampa();
}
else if (peca == "bracadeira_superior") {
    bracadeira_superior();
}
else if (peca == "bracadeira_inferior") {
    bracadeira_inferior();
}
else {
    // CONJUNTO MONTADO / EXPLODIDO
    e = explodir ? 1 : 0;

    // Caixa
    color("LightSteelBlue") caixa();

    // Tampa: na calha (montada) ou ligeiramente puxada para fora
    // (explodida em 15 mm para que se veja, mas com o furo lateral
    // a passar por cima do furo da caixa para confirmar o alinhamento)
    lid_x_offset = -cav_comp/2 + lid_x/2;
    tampa_x_explodido = lid_x_offset + 15*e;
    tampa_z = cav_top;
    color("Khaki")
        translate([tampa_x_explodido, 0, tampa_z]) tampa();

    // Bracadeira superior
    sup_top_z = -joint_h_dente - 25*e;
    sup_translate_z = sup_top_z
                      - (clamp_top_h + joint_boss_h + joint_h_dente);
    color("Salmon")
        translate([0, 0, sup_translate_z])
            bracadeira_superior();

    // Bracadeira inferior
    sup_block_bottom_z = sup_translate_z;
    bot_top_z = sup_block_bottom_z - 2*raio_t * e - 25*e;
    bot_translate_z = bot_top_z - clamp_top_h;
    color("LightSteelBlue")
        translate([0, 0, bot_translate_z])
            bracadeira_inferior();

    // Parafuso M4 central ilustrativo
    %translate([0, 0, fundo - m4_head_h])
        cylinder(d = 4, h = 18);

    // Parafuso M3 lateral (trava da tampa) ilustrativo
    %translate([side_screw_x, ext_larg/2, side_screw_z])
        rotate([-90, 0, 0])
            cylinder(d = 3, h = 12);

    // Tubo ilustrativo
    tube_z = (sup_block_bottom_z + (bot_translate_z + clamp_top_h)) / 2;
    %translate([0, 0, tube_z])
        rotate([0, 90, 0])
            cylinder(r = raio_t, h = clamp_x + 80, center = true);
}
