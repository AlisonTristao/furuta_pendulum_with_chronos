function exporta_dados_artigo(raiz_vini, destino)
%EXPORTA_DADOS_ARTIGO Converte a simulação do furuta-chronos-acados para o formato de artigo_figuras/dados.
%
%   exporta_dados_artigo(raiz_vini, destino)
%
%   raiz_vini : pasta do clone de github.com/viniciusmorenosanches/furuta-chronos-acados, já com
%               results/comparison.mat (compare_chronos_acados) e results/paper_figures_data.mat
%               (make_paper_figures) gerados.
%   destino   : pasta de saída, por exemplo artigo_figuras/dados_mu2_1.2e-4. Recebe os 4 .mat das figuras de
%               simulação, figs. 5 a 8 (sim_methods_states, sim_methods_timing, sim_chronos_acados_states,
%               sim_chronos_acados_timing), que o figuras_artigo.py lê com FIG_DADOS=<destino>, e a
%               subpasta brutos/ com a cópia de results/comparison.mat, paper_figures_data.mat,
%               comparison.md e comparison.tex (os dados completos da simulação).
%
%   Cada .mat tem structs c00, c01, ... com x, y, axes (painel, 1 = de cima), label, color, width e dashes,
%   o mesmo formato das curvas extraídas dos PDFs (extrair.py). A corrida mostrada é a mesma do
%   make_paper_figures (a semente salva em paper_figures_data.mat).
%
%   Escrito num PC sem MATLAB (12/12/2026), ainda não executado: na primeira execução, confira as figuras contra
%   results/*.png do make_paper_figures.

if nargin < 2, error('uso: exporta_dados_artigo(raiz_vini, destino)'); end
if ~exist(destino, 'dir'), mkdir(destino); end
D = load(fullfile(raiz_vini, 'results', 'comparison.mat'));
P = load(fullfile(raiz_vini, 'results', 'paper_figures_data.mat'));
R = D.R; seeds = D.seeds;
j = find(seeds == P.seed, 1);
fprintf('semente mostrada: %d\n', P.seed);

% dados brutos: no repositório do Vinícius, results/ é ignorado pelo git (foi assim que os do artigo se
% perderam). Copia para destino/brutos, que entra no commit deste repositório.
brutos = fullfile(destino, 'brutos');
if ~exist(brutos, 'dir'), mkdir(brutos); end
for f = {'comparison.mat', 'paper_figures_data.mat', 'comparison.md', 'comparison.tex'}
    src = fullfile(raiz_vini, 'results', f{1});
    if exist(src, 'file'), copyfile(src, brutos); else, warning('não achei %s', src); end
end
fprintf('dados brutos copiados para %s\n', brutos);

% rótulos, cores e estilos iguais aos do artigo (figuras_artigo.py)
SOL = '[] 0'; TRA = '[ 6 3.6 ] 0'; PON = '[ .6 1.8 ] 0';
est = struct( ...
    'warm',  {{'CHRONOS warm-start', [0.000 0.721 0.580], SOL}}, ...
    'taylor',{{'CHRONOS Taylor',     [0.930 0.500 0.670], SOL}}, ...
    'iter',  {{'CHRONOS iterative',  [0.150 0.490 0.881], SOL}}, ...
    'rti',   {{'acados RTI',         [0.961 0.450 0.190], TRA}}, ...
    'sqp',   {{'acados SQP5',        [0.949 0.650 0.000], TRA}});

% Fig. 5: estados dos três métodos
lab_m = {'warm', 'Warm-start'; 'taylor', 'Taylor'; 'iter', 'Iterative'};
salva(destino, 'sim_methods_states', estados(R, j, est, lab_m, PON));

% Fig. 6: (a) t_c por amostra; (b) normas de P_k (cheia) e da estimativa (tracejada)
C = {};
for a = 1:size(lab_m, 1)
    e = est.(lab_m{a,1}); L = corrida(R, e{1}, j);
    C{end+1} = curva(1, L.t, L.tc_ms, lab_m{a,2}, e{2}, SOL); %#ok<AGROW>
end
nomes_P = {P.P_norm.method};
for a = 1:size(lab_m, 1)
    e = est.(lab_m{a,1}); L = corrida(R, e{1}, j);
    k = find(strcmp(nomes_P, e{1}), 1);
    C{end+1} = curva(2, L.t, P.P_norm(k).true, lab_m{a,2}, e{2}, SOL); %#ok<AGROW>
    C{end+1} = curva(2, L.t, P.P_norm(k).estimate, '', e{2}, TRA); %#ok<AGROW>
end
salva(destino, 'sim_methods_timing', C);

% Fig. 7: CHRONOS iterativo x acados, estados
lab_v = {'iter', 'CHRONOS iterative'; 'rti', 'acados RTI'; 'sqp', 'acados SQP'};
salva(destino, 'sim_chronos_acados_states', estados(R, j, est, lab_v, PON));

% Fig. 8: (a) t_c da corrida mostrada; (b) distribuição de t_c em todas as corridas
lab_t = {'warm', 'CHRONOS warm-start'; 'iter', 'CHRONOS iterative'; 'rti', 'acados RTI'; 'sqp', 'acados SQP'};
C = {};
for a = 1:size(lab_t, 1)
    e = est.(lab_t{a,1}); r = R(find(strcmp({R.name}, e{1}), 1));
    L = r.log(j);
    C{end+1} = curva(1, L.t, L.tc_ms, lab_t{a,2}, e{2}, e{3}); %#ok<AGROW>
    tc = sort(cell2mat(arrayfun(@(Lk) Lk.tc_ms(~isnan(Lk.tc_ms)), r.log, 'UniformOutput', false)));
    C{end+1} = curva(2, tc, (1:numel(tc))/numel(tc), lab_t{a,2}, e{2}, e{3}); %#ok<AGROW>
end
salva(destino, 'sim_chronos_acados_timing', C);
fprintf('dados em %s\n', destino);
end

% ------------------------------------------------------------------------------------------------
function C = estados(R, j, est, lista, PON)
C = {};
for a = 1:size(lista, 1)
    e = est.(lista{a,1}); L = corrida(R, e{1}, j);
    C{end+1} = curva(1, L.t, L.x(1,:), lista{a,2}, e{2}, e{3}); %#ok<AGROW>
    C{end+1} = curva(2, L.t, L.x(2,:), lista{a,2}, e{2}, e{3}); %#ok<AGROW>
    C{end+1} = curva(3, L.t, L.u, lista{a,2}, e{2}, e{3}); %#ok<AGROW>
end
C{end+1} = curva(1, L.t, L.ref, 'Reference', [0 0 0], PON);
end

function L = corrida(R, nome, j)
i = find(strcmp({R.name}, nome), 1);
if isempty(i), error('controlador "%s" não está em comparison.mat (nomes: %s)', nome, strjoin({R.name}, ', ')); end
L = R(i).log(j);
end

function c = curva(eixo, x, y, label, cor, dashes)
ok = ~isnan(x) & ~isnan(y);
c = struct('x', double(x(ok)), 'y', double(y(ok)), 'axes', eixo, 'label', label, ...
           'color', cor, 'width', 1.0, 'dashes', dashes);
end

function salva(pasta, nome, C)
s = struct();
for i = 1:numel(C), s.(sprintf('c%02d', i-1)) = C{i}; end
save(fullfile(pasta, [nome '.mat']), '-struct', 's', '-v7');
end
