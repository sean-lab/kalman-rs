// 화면 아래의 설명 카드. 그림만으로 읽기 어려운 것을 풀어 쓴다.
//
// 페이지에 <div class="explain" data-page="comparison"></div>를 두면 그 페이지의 카드를
// 지금 언어(common.js의 LANG)로 채운다. 카드마다 id가 explain-<key>라서 화면 안의 링크로 바로 갈 수 있다.
// 수치는 모두 radar-app/src의 상수와 같아야 한다. 상수를 바꾸면 여기도 고친다.
"use strict";

const EXPLAIN_TITLE = { ko: "화면 읽는 법", en: "How to read this screen", ja: "画面の見方" };

const EXPLAIN = {
  comparison: [
    {
      key: "cv",
      ko: ["등속 EKF: 표적이 지금처럼 계속 날아간다고 본다", `
<p>칼만 필터는 두 단계를 되풀이한다. 다음 측정이 올 때까지 표적이 어디로 갈지 <b>예측</b>하고, 측정이 오면 예측과 측정을 각각의 불확실성에 맞춰 섞어 추정을 <b>보정</b>한다.</p>
<p><b>등속(constant velocity) 모델</b>은 표적이 지금의 속도와 방향 그대로 날아간다고 가정한다. 필터가 기억하는 상태는 위치 3개와 속도 3개, 모두 6개다.</p>
<p>레이더는 위치를 직접 주지 않고 거리, 방위각, 고각을 측정한다. 이 셋과 위치의 관계는 직선이 아니어서 기본 칼만 필터를 그대로 쓸 수 없다. <b>확장 칼만 필터(EKF)</b>는 예측 위치 근처에서 이 관계를 직선으로 근사해 계산한다.</p>
<p>실제 표적은 가끔 선회한다. 등속 모델은 선회를 예측하지 못한 가속도로 취급한다. 이 앱의 등속 EKF는 표준편차 6 m/s²의 무작위 가속도를 가정해, 측정이 없는 동안 불확실성 σ를 키운다. 선회까지 모델 하나로 감당해야 해서 크게 잡았다.</p>
<p><b>약점</b>: 선회하는 동안 예측이 표적보다 바깥쪽으로 빗나간다. 측정 간격이 길수록 더 크게 빗나가므로, 4초마다 측정하는 기계식 레이더에서 오차가 특히 커진다.</p>`],
      en: ["Constant-velocity EKF: assume the target keeps flying as it is", `
<p>A Kalman filter repeats two steps. It <b>predicts</b> where the target will be when the next measurement arrives, and when the measurement comes it <b>updates</b> the estimate by blending prediction and measurement according to how uncertain each one is.</p>
<p>The <b>constant-velocity model</b> assumes the target keeps its current speed and heading. The filter's state is six numbers: three for position and three for velocity.</p>
<p>A radar does not report position directly; it measures range, azimuth and elevation, and those are not a straight-line function of position, so the basic Kalman filter can't be used as is. The <b>extended Kalman filter (EKF)</b> approximates the relationship with a straight line around the predicted position.</p>
<p>Real targets turn now and then. The constant-velocity model treats a turn as acceleration it could not predict. This app's CV EKF assumes random acceleration with a standard deviation of 6 m/s², which makes the uncertainty σ grow while no measurement arrives. The value is large because one model has to cover turns too.</p>
<p><b>Weak spot</b>: during a turn the prediction overshoots to the outside of the target's path. The longer the gap between measurements, the bigger the miss, so the error is largest on the mechanical radar, which measures every 4 seconds.</p>`],
      ja: ["等速EKF：目標が今のまま飛び続けると仮定する", `
<p>カルマンフィルタは二つの手順を繰り返す。次の測定までに目標がどこへ行くかを<b>予測</b>し、測定が来たら予測と測定をそれぞれの不確かさに応じて混ぜ、推定を<b>更新</b>する。</p>
<p><b>等速（constant velocity）モデル</b>は、目標が今の速度と向きのまま飛ぶと仮定する。フィルタが持つ状態は位置3つと速度3つの計6つだ。</p>
<p>レーダーは位置を直接ではなく、距離・方位角・高低角を測定する。この3つと位置の関係は直線ではないので、基本のカルマンフィルタはそのまま使えない。<b>拡張カルマンフィルタ（EKF）</b>は、予測位置の近くでこの関係を直線で近似して計算する。</p>
<p>実際の目標はときどき旋回する。等速モデルは旋回を予測できなかった加速度として扱う。このアプリの等速EKFは標準偏差6 m/s²のランダムな加速度を仮定し、測定がない間は不確かさσを大きくしていく。旋回まで一つのモデルで受け持つので、大きめにしてある。</p>
<p><b>弱点</b>：旋回中は予測が目標の外側へずれる。測定の間隔が長いほど大きくずれるので、4秒ごとに測定する機械走査レーダーで誤差が特に大きくなる。</p>`],
    },
    {
      key: "imm",
      ko: ["IMM: 직진·좌선회·우선회 모델을 함께 돌린다", `
<p><b>IMM(Interacting Multiple Model, 상호작용 다중 모델)</b>은 서로 다른 움직임을 가정한 필터 여러 개를 함께 돌리고, 측정이 올 때마다 어느 모델이 맞는지 확률을 다시 계산한다.</p>
<p>이 앱의 IMM은 모델 세 개를 쓴다. <b>직진</b>(무작위 가속도 2 m/s²), <b>좌선회</b>와 <b>우선회</b>(초당 2.5° 선회, 무작위 가속도 3 m/s²)다. 직진 모델이 선회까지 맡지 않아도 되니 등속 EKF의 6 m/s²보다 작게 잡을 수 있고, 그만큼 직진 구간의 추정이 덜 흔들린다. 실제 선회율(1~3°/s)과 2.5°/s의 차이는 선회 모델의 무작위 가속도가 흡수한다.</p>
<p>한 주기는 이렇게 돈다.</p>
<ol><li><b>섞기</b>: 지난 확률에 따라 세 모델의 추정을 서로 섞어 각 모델의 출발점을 정한다.</li>
<li><b>예측</b>: 모델마다 자기 방식대로 움직임을 예측한다.</li>
<li><b>보정과 확률 갱신</b>: 측정이 자기 예측과 가까운 모델일수록 확률이 오른다.</li>
<li><b>출력</b>: 세 추정을 확률로 가중 평균한다.</li></ol>
<p>모델 사이를 오갈 확률도 가정한다. 한 모델에 평균 15초 머물고, 직진과 선회 사이만 오가며, 좌선회에서 우선회로 바로 넘어가지는 않는다고 본다.</p>
<p>처리 과정의 ⑥ 모드 막대와 오른쪽 아래 '선회 확률' 그래프가 IMM의 모델 확률이다. 흰 띠(실제 선회 구간)에서 확률이 함께 오르면 IMM이 선회를 제때 알아챘다.</p>`],
      en: ["IMM: run straight, left-turn and right-turn models together", `
<p>An <b>IMM (Interacting Multiple Model)</b> filter runs several filters that assume different motions, and after every measurement it recomputes how likely each model is.</p>
<p>This app's IMM has three models: <b>straight</b> (random acceleration 2 m/s²), and <b>left turn</b> and <b>right turn</b> (turning at 2.5°/s, random acceleration 3 m/s²). Because the straight model no longer has to cover turns, its acceleration can be smaller than the CV EKF's 6 m/s², so the estimate shakes less on straight legs. The gap between the real turn rates (1–3°/s) and 2.5°/s is absorbed by the turn models' random acceleration.</p>
<p>One cycle goes like this:</p>
<ol><li><b>Mix</b>: blend the three models' estimates using the previous probabilities to get each model's starting point.</li>
<li><b>Predict</b>: each model predicts the motion its own way.</li>
<li><b>Update and reweight</b>: the closer a measurement is to a model's prediction, the more that model's probability rises.</li>
<li><b>Output</b>: average the three estimates, weighted by probability.</li></ol>
<p>Switching between models also has assumed odds: a model lasts 15 seconds on average, switches only between straight and turning, and never jumps straight from a left turn to a right turn.</p>
<p>The ⑥ Mode bar in the processing view and the turn probability chart at the bottom right show the IMM's model probabilities. When the probability rises where the white bands (actual turns) are, the IMM has caught the turn.</p>`],
      ja: ["IMM：直進・左旋回・右旋回のモデルを同時に動かす", `
<p><b>IMM（Interacting Multiple Model、相互作用多重モデル）</b>は、異なる動きを仮定したフィルタを複数同時に動かし、測定が来るたびにどのモデルが合っているかの確率を計算し直す。</p>
<p>このアプリのIMMはモデルを三つ使う。<b>直進</b>（ランダム加速度2 m/s²）と、<b>左旋回</b>・<b>右旋回</b>（毎秒2.5°で旋回、ランダム加速度3 m/s²）だ。直進モデルが旋回まで受け持たなくてよいので等速EKFの6 m/s²より小さくでき、その分直進区間の推定がぶれにくい。実際の旋回率（1〜3°/s）と2.5°/sの差は、旋回モデルのランダム加速度が吸収する。</p>
<p>1周期はこう進む。</p>
<ol><li><b>混合</b>：前回の確率に応じて三つのモデルの推定を混ぜ、各モデルの出発点を決める。</li>
<li><b>予測</b>：モデルごとに自分のやり方で動きを予測する。</li>
<li><b>更新と確率の更新</b>：測定が自分の予測に近いモデルほど確率が上がる。</li>
<li><b>出力</b>：三つの推定を確率で重み付け平均する。</li></ol>
<p>モデル間を移る確率も仮定する。一つのモデルに平均15秒とどまり、直進と旋回の間だけを行き来し、左旋回から右旋回へ直接は移らないとみなす。</p>
<p>処理過程の⑥モードのバーと、右下の「旋回確率」グラフがIMMのモデル確率だ。白い帯（実際の旋回区間）と確率が上がる区間が重なれば、IMMは旋回を正しく捉えている。</p>`],
    },
    {
      key: "scopes",
      ko: ["두 레이더는 언제 측정하나", `
<p><b>기계식</b>: 안테나가 4초에 한 바퀴 돌고, 빔이 표적 방위를 지나갈 때만 측정한다. 그래서 한 표적의 측정 간격은 4초쯤이고, 그 사이에는 예측만으로 버틴다.</p>
<p><b>AESA</b>: 안테나가 돌지 않고 빔을 전자적으로 옮긴다. 탐색 빔은 360°를 3° 칸 120개로 나눠 4초에 한 번씩 모두 보되, 칸의 순서를 프레임마다 새로 섞는다. 스코프 여기저기서 깜빡이는 옅은 파란 부채꼴이 탐색 빔이다.</p>
<p>그 사이사이 트랙마다 <b>추적 빔</b>(진한 파란 선)을 따로 보낸다. 트랙의 불확실성 σ가 마지막 갱신 때보다 1.3배 커지면 보내되, 0.4초보다 자주 보내지 않고 2초보다 늦지 않게 보낸다. 표적이 예측 방향에서 1° 넘게 벗어나 있으면 빔이 빗나간다(빨간 선).</p>
<p>두 레이더의 측정 정밀도는 같다(거리 50 m, 각도 0.3°). 결과의 차이는 얼마나 자주 측정하느냐에서 생긴다. 화면에서는 기계식에 관한 것을 모두 호박색으로, AESA에 관한 것을 모두 파란색으로 그린다.</p>`],
      en: ["When does each radar measure?", `
<p><b>Mechanical</b>: the antenna turns once every 4 seconds and measures a target only when the beam sweeps past its bearing. So each target is measured about every 4 seconds, and in between the filter has only its prediction.</p>
<p><b>AESA</b>: the antenna does not turn; the beam is steered electronically. The search beam splits the circle into 120 cells of 3° and covers all of them every 4 seconds, in a newly shuffled order each frame. The faint blue wedges flashing around the scope are the search beam.</p>
<p>In between, it sends a separate <b>track beam</b> (bright blue line) to each track: when the track's uncertainty σ has grown to 1.3 times its value at the last update, but never more often than every 0.4 seconds and never later than every 2 seconds. If the target is more than 1° off the predicted direction, the beam misses (red line).</p>
<p>Both radars measure equally well (50 m in range, 0.3° in angle). The difference in results comes from how often they measure. On screen, everything about the mechanical radar is drawn in amber and everything about the AESA in blue.</p>`],
      ja: ["二つのレーダーはいつ測定するか", `
<p><b>機械走査</b>：アンテナが4秒で1回転し、ビームが目標の方位を通るときだけ測定する。そのため一つの目標の測定間隔は約4秒で、その間は予測だけでしのぐ。</p>
<p><b>AESA</b>：アンテナは回らず、ビームを電子的に動かす。捜索ビームは360°を3°のセル120個に分けて4秒ごとにすべて見るが、セルの順番はフレームごとに並べ替える。スコープのあちこちで光る薄い青の扇形が捜索ビームだ。</p>
<p>その合間にトラックごとに<b>追尾ビーム</b>（濃い青の線）を送る。トラックの不確かさσが前回の更新時の1.3倍になったら送るが、0.4秒より頻繁には送らず、2秒より遅れないようにする。目標が予測方向から1°以上ずれているとビームは外れる（赤い線）。</p>
<p>二つのレーダーの測定精度は同じだ（距離50 m、角度0.3°）。結果の差は、どれだけ頻繁に測定するかから生まれる。画面では機械走査に関するものをすべて琥珀色で、AESAに関するものをすべて青で描く。</p>`],
    },
    {
      key: "steps",
      ko: ["처리 과정 ①~⑥", `
<p>아래 두 화면은 고른 표적의 마지막 측정 한 번을 단계별로 보여 준다.</p>
<ol><li><b>빔</b>: 이 측정을 어떤 빔으로 얻었는지.</li>
<li><b>측정</b>: 마지막 측정이 몇 초 전, 몇 km에서 들어왔는지.</li>
<li><b>예측</b>: 지난 갱신부터 이번 측정까지 흐른 시간 동안 σ가 얼마나 커졌는지. 시간이 길수록 많이 커진다.</li>
<li><b>연관</b>: 이 측정이 이 트랙의 것인지 판정한다. d²는 예측과 측정의 거리를 불확실성으로 나눠 계산한 값(마할라노비스 거리의 제곱)이다. 게이트 16.3보다 작으면 이 트랙의 측정으로 받아들인다. 정상적인 측정이라면 99.9%가 이 안에 들어온다.</li>
<li><b>보정</b>: 측정과 예측의 차이(잔차) 중 얼마를 반영했는지. 예측이 불확실할수록 측정을 더 믿어 많이 반영한다. 이 비율이 칼만 이득이다.</li>
<li><b>모드</b>(IMM만): 직진·좌선회·우선회 모델의 확률.</li></ol>
<p>그림에서 점선 원은 측정 직전의 예측과 ±σ, 굵은 선은 보정으로 옮긴 거리, 사각형과 원은 지금의 추정과 ±σ다.</p>`],
      en: ["Processing steps ①–⑥", `
<p>The two lower panels break the selected target's latest measurement into steps.</p>
<ol><li><b>Beam</b>: which beam produced this measurement.</li>
<li><b>Measure</b>: how many seconds ago the latest measurement arrived, and at what range.</li>
<li><b>Predict</b>: how much σ grew between the previous update and this measurement. The longer the gap, the more it grows.</li>
<li><b>Associate</b>: decide whether the measurement belongs to this track. d² is the distance between prediction and measurement scaled by the uncertainty (the squared Mahalanobis distance). If it is below the gate of 16.3, the measurement is accepted for this track; 99.9% of normal measurements fall inside.</li>
<li><b>Update</b>: how much of the gap between measurement and prediction (the residual) was applied. The less certain the prediction, the more the filter trusts the measurement. That fraction is the Kalman gain.</li>
<li><b>Mode</b> (IMM only): the probabilities of the straight, left-turn and right-turn models.</li></ol>
<p>In the picture, the dashed circle is the prediction and ±σ just before the measurement, the thick line is how far the update moved it, and the square and circle are the current estimate and ±σ.</p>`],
      ja: ["処理過程①〜⑥", `
<p>下の二つの画面は、選んだ目標の最新の測定1回を段階ごとに見せる。</p>
<ol><li><b>ビーム</b>：この測定をどのビームで得たか。</li>
<li><b>測定</b>：最新の測定が何秒前、何kmで入ってきたか。</li>
<li><b>予測</b>：前回の更新から今回の測定までの時間でσがどれだけ大きくなったか。時間が長いほど大きくなる。</li>
<li><b>関連付け</b>：この測定がこのトラックのものかを判定する。d²は予測と測定の距離を不確かさで割って測った値（マハラノビス距離の2乗）だ。ゲート16.3より小さければこのトラックの測定として受け入れる。正常な測定なら99.9%がこの内側に入る。</li>
<li><b>更新</b>：測定と予測の差（残差）のうちどれだけを反映したか。予測が不確かなほど測定を信じて多く反映する。この割合がカルマンゲインだ。</li>
<li><b>モード</b>（IMMのみ）：直進・左旋回・右旋回モデルの確率。</li></ol>
<p>図の破線の円は測定直前の予測と±σ、太い線は更新で動かした距離、四角と円は現在の推定と±σだ。</p>`],
    },
    {
      key: "table",
      ko: ["누적 비교 표의 항목", `
<ul><li><b>측정 오차</b>: 측정값 자체가 참값에서 벗어난 정도(제곱평균제곱근). 두 레이더가 거의 같다.</li>
<li><b>추적 오차(갱신 직후)</b>: 측정으로 보정한 바로 뒤 추정의 오차.</li>
<li><b>추적 오차(연속)</b>: 0.1초마다 계산한 오차. 측정 사이의 예측 구간까지 들어가므로, 화면에서 실제로 보는 오차에 가장 가깝다.</li>
<li><b>갱신 간격</b>: 한 트랙이 측정으로 갱신되는 평균 간격.</li>
<li><b>확정 시간</b>: 처음 생긴 임시 트랙이 확정 트랙이 되기까지 걸린 시간. 측정이 세 번 연관되면 확정한다.</li>
<li><b>미추적 비율</b>: 범위 안에 있는 표적에 확정 트랙이 없던 시간의 비율.</li>
<li><b>추적 빔 시간</b>: AESA가 추적 빔에 쓴 시간의 비율. 이만큼 탐색이 느려진다.</li></ul>
<p>추적 오차 두 행에서 굵은 밑줄은 네 조합 중 가장 작은 값이다. 기계식 두 대는 똑같은 측정값을 받고 필터만 다르다. AESA 두 대는 필터가 계산한 σ에 따라 추적 빔을 보내는 때가 달라지므로 측정값도 조금씩 다르다.</p>`],
      en: ["The rows of the running comparison", `
<ul><li><b>Measurement error</b>: how far the raw measurements are from the truth (root mean square). Almost the same for both radars.</li>
<li><b>Track error (after update)</b>: the estimate's error right after a measurement updates it.</li>
<li><b>Track error (continuous)</b>: the error sampled every 0.1 seconds, including the prediction between measurements. This is closest to what you actually see on screen.</li>
<li><b>Update interval</b>: the average time between measurement updates of a track.</li>
<li><b>Time to confirm</b>: how long a new tentative track takes to become confirmed. Three associated measurements confirm it.</li>
<li><b>Untracked time</b>: the share of time a target in range had no confirmed track.</li>
<li><b>Track beam time</b>: the share of the AESA's time spent on track beams. Search slows down by that much.</li></ul>
<p>In the two track-error rows, the bold underlined value is the smallest of the four combinations. The two mechanical radars receive exactly the same measurements; only the filter differs. The two AESAs send track beams at different moments depending on the σ their filter computes, so their measurements differ slightly.</p>`],
      ja: ["累積比較の表の項目", `
<ul><li><b>測定誤差</b>：測定値そのものが真値からずれている大きさ（二乗平均平方根）。二つのレーダーでほぼ同じ。</li>
<li><b>追尾誤差（更新直後）</b>：測定で更新した直後の推定の誤差。</li>
<li><b>追尾誤差（連続）</b>：0.1秒ごとに測った誤差。測定の間の予測区間も含むので、画面で実際に見る誤差にいちばん近い。</li>
<li><b>更新間隔</b>：一つのトラックが測定で更新される平均の間隔。</li>
<li><b>確定までの時間</b>：新しくできた仮トラックが確定トラックになるまでの時間。測定が3回関連付けられると確定する。</li>
<li><b>未追尾の割合</b>：範囲内の目標に確定トラックがなかった時間の割合。</li>
<li><b>追尾ビームの時間</b>：AESAが追尾ビームに使った時間の割合。その分だけ捜索が遅くなる。</li></ul>
<p>追尾誤差の2行では、太字の下線が4つの組み合わせのうち最も小さい値だ。機械走査の2基はまったく同じ測定値を受け取り、フィルタだけが違う。AESAの2基はフィルタが計算したσに応じて追尾ビームを送るタイミングが変わるので、測定値も少しずつ違う。</p>`],
    },
    {
      key: "charts",
      ko: ["오른쪽 아래 그래프 세 개", `
<p><b>불확실성 σ</b>: 필터가 스스로 계산한 위치 불확실성이다. 측정이 없는 동안 올라가다 측정이 오면 뚝 떨어져 톱니 모양이 된다. 점은 측정으로 갱신된 순간이다. 기계식은 톱니가 크고 듬성듬성하고, AESA는 작고 촘촘하다.</p>
<p><b>실제 위치 오차</b>: 추정과 참값 사이의 거리다. 필터는 이 값을 모르지만 시뮬레이션이라 계산할 수 있다. 오차가 σ와 함께 오르내리면, 필터가 계산한 불확실성이 실제 오차와 맞는다.</p>
<p><b>선회 확률</b>(IMM만): 좌선회와 우선회 모델의 확률을 더한 값이다. 흰 띠가 실제 선회 구간이다.</p>`],
      en: ["The three charts at the bottom right", `
<p><b>Uncertainty σ</b>: the position uncertainty the filter computes for itself. It climbs while no measurement arrives and drops when one does, giving a sawtooth. The dots mark updates from measurements. The mechanical radar's teeth are tall and far apart; the AESA's are small and close together.</p>
<p><b>Actual position error</b>: the distance between the estimate and the truth. The filter can't know it, but the simulation can. When the error rises and falls with σ, the filter has a sound idea of its own uncertainty.</p>
<p><b>Turn probability</b> (IMM only): the left-turn and right-turn models' probabilities added together. The white bands are the actual turns.</p>`],
      ja: ["右下の三つのグラフ", `
<p><b>不確かさσ</b>：フィルタが自分で計算した位置の不確かさだ。測定がない間は上がり、測定が来るとすとんと下がって、のこぎりの歯の形になる。点は測定で更新された時点だ。機械走査は歯が大きくまばらで、AESAは小さく細かい。</p>
<p><b>実際の位置誤差</b>：推定と真値の距離だ。フィルタはこの値を知らないが、シミュレーションなので計算できる。誤差がσと一緒に上下していれば、フィルタは自分の不確かさを正しく把握している。</p>
<p><b>旋回確率</b>（IMMのみ）：左旋回と右旋回モデルの確率を足した値だ。白い帯が実際の旋回区間だ。</p>`],
    },
    {
      key: "setup",
      ko: ["시뮬레이션 설정", `
<p>레이더 반경 40 km 안에 항공기 7대가 날아다닌다. 고도는 2.5~11 km, 속도는 140~250 m/s다. 각 항공기는 12~30초마다 직진하거나 초당 1~3°로 선회하기 시작하고(250 m/s에서 약 1.3 g), 일부는 상승하거나 강하한다.</p>
<p>탐색 빔의 탐지 확률은 90%, 추적 빔은 95%로 고정했고, 한 바퀴에 평균 한 번꼴로 아무것도 없는 곳에서 오탐이 생긴다. 모든 수치는 설명을 위해 가정한 값이며 실제 장비의 성능이 아니다.</p>`],
      en: ["Simulation setup", `
<p>Seven aircraft fly within 40 km of the radar, at 2.5–11 km altitude and 140–250 m/s. Every 12–30 seconds each one either flies straight or starts turning at 1–3°/s (about 1.3 g at 250 m/s), and some climb or descend.</p>
<p>Detection probability is fixed at 90% for the search beam and 95% for a track beam, and about one false detection per revolution appears where there is nothing. All figures are illustrative assumptions, not real equipment performance.</p>`],
      ja: ["シミュレーションの設定", `
<p>レーダーの半径40 km以内を航空機7機が飛ぶ。高度は2.5〜11 km、速度は140〜250 m/sだ。各機は12〜30秒ごとに直進するか毎秒1〜3°で旋回を始め（250 m/sで約1.3 G）、一部は上昇や降下をする。</p>
<p>探知確率は捜索ビーム90%、追尾ビーム95%に固定し、1回転に平均1回ほど何もない所で誤探知が出る。数値はすべて説明のための仮定値で、実際の装備の性能ではない。</p>`],
    },
  ],

  classic: [
    {
      key: "ppi",
      ko: ["2D 평면 스코프(PPI)", `
<p>기계식 레이더 한 대(등속 EKF)가 보는 장면이다. 가운데가 레이더이고 위쪽이 북쪽이다. 초록 선이 4초에 한 바퀴 도는 안테나 방향이다.</p>
<p>밝은 사각형은 <b>확정 트랙</b>, 흐린 사각형은 아직 확인 중인 <b>임시 트랙</b>, 작은 점은 <b>측정값</b>, 트랙 뒤의 선은 지나온 궤적이다. 트랙 옆 숫자는 고도와 속도이고, 화살표는 상승(↑)과 강하(↓)를 뜻한다. '참값'을 켜면 항공기의 실제 위치가 마름모로 나온다.</p>`],
      en: ["2D plan view (PPI)", `
<p>This is what one mechanical radar with a constant-velocity EKF sees. The radar is at the center and north is up. The green line is the antenna direction, turning once every 4 seconds.</p>
<p>Bright squares are <b>confirmed tracks</b>, faint squares are <b>tentative tracks</b> still being checked, small dots are <b>measurements</b>, and the line behind a track is where it has been. The numbers next to a track are altitude and speed; the arrow means climbing (↑) or descending (↓). Turn on Truth to see each aircraft's real position as a diamond.</p>`],
      ja: ["2D平面スコープ（PPI）", `
<p>機械走査レーダー1基（等速EKF）が見ている場面だ。中央がレーダーで、上が北だ。緑の線は4秒で1回転するアンテナの向きだ。</p>
<p>明るい四角は<b>確定トラック</b>、薄い四角はまだ確認中の<b>仮トラック</b>、小さな点は<b>測定値</b>、トラックの後ろの線は通ってきた航跡だ。トラック横の数字は高度と速度で、矢印は上昇（↑）と降下（↓）を表す。「真値」をオンにすると航空機の実際の位置がひし形で出る。</p>`],
    },
    {
      key: "life",
      ko: ["트랙이 생기고 사라지는 과정", `
<p>어느 트랙에도 연관되지 않은 측정이 들어오면 그 자리에 <b>임시 트랙</b>을 만든다. 처음에는 속도를 모르므로 불확실성을 크게 잡는다.</p>
<p>측정이 세 번 연관되면 <b>확정 트랙</b>이 된다. 기계식 레이더는 한 바퀴에 한 번 측정하므로 확정까지 8초쯤 걸린다.</p>
<p>측정이 끊기면 트랙을 지운다. 임시 트랙은 10초, 확정 트랙은 18초 동안 갱신이 없으면 지운다. 가끔 아무것도 없는 곳에서 생긴 오탐이 임시 트랙을 만들었다가, 다음 측정이 이어지지 않아 곧 사라진다.</p>`],
      en: ["How tracks appear and disappear", `
<p>A measurement that doesn't associate with any track starts a <b>tentative track</b> at that spot. Its speed is unknown at first, so its uncertainty starts large.</p>
<p>After three associated measurements it becomes a <b>confirmed track</b>. The mechanical radar measures once per revolution, so confirmation takes about 8 seconds.</p>
<p>Tracks are dropped when measurements stop: a tentative track after 10 seconds without an update, a confirmed track after 18. Now and then a false detection where nothing is there starts a tentative track that vanishes soon after, because no measurement follows it.</p>`],
      ja: ["トラックができて消えるまで", `
<p>どのトラックにも関連付けられない測定が入ると、その場所に<b>仮トラック</b>を作る。最初は速度が分からないので、不確かさを大きくとる。</p>
<p>測定が3回関連付けられると<b>確定トラック</b>になる。機械走査レーダーは1回転に1回測定するので、確定まで約8秒かかる。</p>
<p>測定が途切れるとトラックを消す。仮トラックは10秒、確定トラックは18秒更新がなければ消す。ときどき何もない所で出た誤探知が仮トラックを作り、次の測定が続かないのですぐ消える。</p>`],
    },
    {
      key: "3d",
      ko: ["3D 화면과 트랙 목록", `
<p>3D 화면은 같은 트랙을 공간에 그린다. 높이 차이가 잘 보이도록 고도를 2배로 늘렸고, 트랙에서 바닥까지 내린 선이 지도 위의 위치다. 드래그하면 돌아가고 휠로 확대한다.</p>
<p>트랙 목록의 <b>±σ</b>는 필터가 계산한 위치 불확실성, <b>갱신</b>은 마지막 측정 뒤로 흐른 시간이다. 갱신이 4초를 넘으면 그만큼 예측만으로 버티는 중이라 σ가 커진다. 맨 아래 '임시'는 아직 확정되지 않은 트랙이다.</p>`],
      en: ["3D view and track list", `
<p>The 3D view draws the same tracks in space. Altitude is stretched ×2 so height differences show, and the line from a track down to the floor marks its position on the map. Drag to rotate; use the wheel to zoom.</p>
<p>In the track list, <b>±σ</b> is the position uncertainty the filter computes, and <b>Updated</b> is the time since the last measurement. When it passes 4 seconds the filter has been running on prediction alone that long, so σ grows. Rows marked tent. at the bottom are tracks not yet confirmed.</p>`],
      ja: ["3D画面とトラック一覧", `
<p>3D画面は同じトラックを空間に描く。高さの違いが見えるよう高度を2倍に伸ばし、トラックから地面に下ろした線が地図上の位置だ。ドラッグで回転、ホイールで拡大する。</p>
<p>トラック一覧の<b>±σ</b>はフィルタが計算した位置の不確かさ、<b>更新</b>は最後の測定からの経過時間だ。4秒を超えるとその間は予測だけでしのいでいるので、σが大きくなる。下の「仮」はまだ確定していないトラックだ。</p>`],
    },
  ],

  intercept: [
    {
      key: "scene",
      ko: ["장면", `
<p>Su-35 한 대가 195 km 밖에서 270 m/s로 다가오고, 구형 F-16과 F-35가 같은 위치에서 250 m/s로 마주 날며 탐지를 시도한다. 표적이 20 km 안으로 들어오면 한 회가 끝나고 잠시 뒤 다음 회가 시작된다.</p>
<p>위쪽 부채꼴은 정면 ±60°, 200 km까지의 레이더 화면이다. 흰 기체가 실제 위치(레이더는 모른다), 옅은 점이 측정값, 색 사각형이 칼만 필터의 트랙이다. 모든 성능 수치는 설명을 위해 가정한 값이다.</p>`],
      en: ["The scene", `
<p>A Su-35 approaches from 195 km at 270 m/s while an old F-16 and an F-35 fly toward it from the same position at 250 m/s, trying to detect it. When the target comes within 20 km the run ends, and the next one starts shortly after.</p>
<p>The fan at the top is the radar display: ±60° off the nose, out to 200 km. The white aircraft is the true position (unknown to the radars), faint dots are measurements and colored squares are Kalman filter tracks. All performance figures are illustrative assumptions.</p>`],
      ja: ["場面", `
<p>Su-35 1機が195 km先から270 m/sで近づき、旧型F-16とF-35が同じ位置から250 m/sで向かい合って飛びながら探知を試みる。目標が20 km以内に入ると1回が終わり、少しして次の回が始まる。</p>
<p>上の扇形は正面±60°、200 kmまでのレーダー画面だ。白い機体が実際の位置（レーダーは知らない）、薄い点が測定値、色付きの四角がカルマンフィルタのトラックだ。性能の数値はすべて説明のための仮定値だ。</p>`],
    },
    {
      key: "pd",
      ko: ["탐지 확률 곡선", `
<p>아래 그래프는 빔으로 표적을 <b>한 번</b> 비췄을 때 탐지할 확률이다. 반사 신호의 세기(신호 대 잡음비)는 거리의 네제곱에 반비례해 줄어들기 때문에, 확률은 어느 거리를 지나면 가파르게 오른다. 탐지 확률이 50%가 되는 거리는 F-16이 55 km, F-35가 105 km다.</p>
<p>표적의 반사 세기는 비출 때마다 무작위로 요동친다고 가정했다(Swerling 1 모델). 그래서 가까이 있어도 가끔 놓치고, 멀어도 가끔 잡힌다. 빔이 여러 번 지나가므로 첫 탐지는 대개 50% 거리보다 멀리서 일어난다.</p>
<p>F-35의 점선은 확인·추적 빔의 곡선이다. 탐색 빔보다 오래 비춰 신호가 4배 강하므로 더 멀리서 잡는다. AESA는 빔을 정면에서 옆으로 돌릴수록 신호가 약해진다(cos³ 근사).</p>`],
      en: ["The detection probability curve", `
<p>The chart shows the probability of detecting the target in <b>one</b> look with a beam. The echo's strength (signal-to-noise ratio) falls with the fourth power of range, so the probability rises steeply once the target is close enough. It reaches 50% at 55 km for the F-16 and 105 km for the F-35.</p>
<p>The echo strength is assumed to fluctuate randomly from look to look (the Swerling 1 model), so a near target is sometimes missed and a far one sometimes caught. Because the beam passes many times, the first detection usually happens farther out than the 50% range.</p>
<p>The F-35's dashed line is for confirmation and track beams. They dwell longer than the search beam, so the signal is four times stronger and detection happens farther out. An AESA loses signal the farther its beam is steered off the nose (a cos³ approximation).</p>`],
      ja: ["探知確率の曲線", `
<p>下のグラフは、ビームで目標を<b>1回</b>照射したときに探知できる確率だ。反射信号の強さ（信号対雑音比）は距離の4乗に反比例して弱くなるので、確率はある距離を過ぎると急に上がる。探知確率が50%になる距離はF-16が55 km、F-35が105 kmだ。</p>
<p>目標の反射の強さは照射ごとにランダムに揺らぐと仮定した（Swerling 1モデル）。そのため近くても見逃すことがあり、遠くてもときどき捉える。ビームが何度も通るので、初探知はたいてい50%距離より遠くで起きる。</p>
<p>F-35の破線は確認・追尾ビームの曲線だ。捜索ビームより長く照射して信号が4倍強いので、より遠くで捉える。AESAはビームを正面から横に振るほど信号が弱くなる（cos³近似）。</p>`],
    },
    {
      key: "scan",
      ko: ["두 레이더의 탐색 방식", `
<p><b>F-16(기계식)</b>: 안테나가 좌우 ±60°를 초당 60°로 쓸고, 높이가 다른 두 줄을 번갈아 본다. 두 줄을 모두 보는 한 프레임이 4초라서, 같은 표적은 4초에 한 번만 비춘다. 화면 위의 '탐색 줄 1/2'가 지금 보는 줄이다.</p>
<p><b>F-35(AESA)</b>: 구역을 4° 칸 30개씩 두 줄, 모두 60칸으로 나누고 프레임마다 순서를 섞어 본다. 한 프레임이 2초다. 그 사이사이 임시 트랙에는 확인 빔을, 확정 트랙에는 추적 빔을 보낸다.</p>`],
      en: ["How the two radars search", `
<p><b>F-16 (mechanical)</b>: the antenna sweeps ±60° at 60° per second and alternates between two bars at different heights. One frame covering both bars takes 4 seconds, so a given target is lit only once every 4 seconds. "Search bar 1/2" at the top shows the current bar.</p>
<p><b>F-35 (AESA)</b>: the sector is split into two bars of 30 cells of 4°, 60 cells in all, visited in a shuffled order each frame. One frame takes 2 seconds. In between, it sends confirmation beams to tentative tracks and track beams to confirmed ones.</p>`],
      ja: ["二つのレーダーの捜索方法", `
<p><b>F-16（機械走査）</b>：アンテナが左右±60°を毎秒60°で走査し、高さの違う2本のバーを交互に見る。2本とも見る1フレームが4秒なので、同じ目標は4秒に1回しか照射されない。上の「捜索バー 1/2」が今見ているバーだ。</p>
<p><b>F-35（AESA）</b>：空域を4°のセル30個ずつ2段、計60セルに分け、フレームごとに順番を並べ替えて見る。1フレームは2秒だ。その合間に、仮トラックには確認ビームを、確定トラックには追尾ビームを送る。</p>`],
    },
    {
      key: "confirm",
      ko: ["첫 탐지와 트랙 확정", `
<p><b>첫 탐지</b>는 처음으로 측정이 생겨 임시 트랙이 만들어진 순간이다. 측정이 세 번 연관되면 <b>트랙 확정</b>이다.</p>
<p>F-16은 다음 측정을 얻으려면 안테나가 다시 돌아올 때까지 4초를 기다려야 한다. 측정이 세 번 모여야 하므로 첫 탐지에서 확정까지 적어도 8초가 걸리고, 그동안 표적은 4 km 넘게 다가온다. 중간에 탐지를 놓치면 더 길어진다.</p>
<p>F-35는 임시 트랙이 생기면 0.3초 간격으로 확인 빔을 보내므로, 대개 1~2초 안에 확정한다. 그래서 첫 탐지와 확정 거리가 대개 거의 같다.</p>
<p>아래 숫자 가운데 '탐색 빔 통과 / 탐지'는 탐색 빔이 표적을 지나간 횟수와 그중 탐지한 횟수, '트랙 갱신'은 트랙이 측정으로 갱신된 횟수다. 평균은 지금까지 끝난 회의 평균이다.</p>`],
      en: ["First detection and track confirmation", `
<p><b>First detection</b> is the moment the first measurement starts a tentative track. Three associated measurements mean the <b>track is confirmed</b>.</p>
<p>The F-16 has to wait 4 seconds for its antenna to come back for each new measurement. With three measurements needed, at least 8 seconds pass between first detection and confirmation, and the target closes by more than 4 km meanwhile. Any missed detection makes it longer.</p>
<p>The F-35 sends confirmation beams every 0.3 seconds once a tentative track exists, so it usually confirms within a second or two. That's why its first-detection and confirmation ranges are usually almost the same.</p>
<p>Among the numbers below, "Beam passes / detections" counts how often the search beam swept over the target and how many of those passes detected it, and "Track updates" counts measurement updates of the track. Averages are over the runs finished so far.</p>`],
      ja: ["初探知とトラック確定", `
<p><b>初探知</b>は最初の測定で仮トラックができた瞬間だ。測定が3回関連付けられると<b>トラック確定</b>だ。</p>
<p>F-16は次の測定を得るのに、アンテナが戻ってくるまで4秒待たねばならない。測定が3回そろう必要があるので、初探知から確定まで最低8秒かかり、その間に目標は4 km以上近づく。途中で探知を逃すとさらに長くなる。</p>
<p>F-35は仮トラックができると0.3秒間隔で確認ビームを送るので、たいてい1〜2秒で確定する。だから初探知と確定の距離はたいていほとんど同じだ。</p>
<p>下の数字のうち「ビーム通過 / 探知」は捜索ビームが目標を通った回数とそのうち探知した回数、「トラック更新」はトラックが測定で更新された回数だ。平均はこれまでに終わった回の平均だ。</p>`],
    },
  ],

  multi: [
    {
      key: "time",
      ko: ["레이더 시간을 어떻게 나눠 쓰나", `
<p>표적 네 대가 115~135 km 밖에서 함께 다가온다. 세 레이더의 측정 정밀도와 탐지 거리는 '접근 표적' 화면과 같고, 다른 것은 시간을 쓰는 방식뿐이다.</p>
<p><b>TWS</b>(기계식, 탐색하며 추적): 안테나가 구역을 계속 쓸고, 지나갈 때마다 그 방향의 트랙을 갱신한다. 네 대 모두 추적하지만 갱신 간격이 4초라 오차가 크다.</p>
<p><b>STT</b>(기계식, 단일 표적 추적): 첫 트랙이 확정되면 안테나를 그 표적에 고정하고 0.1초마다 측정한다. 그 표적은 가장 정확하게 추적하지만, 탐색을 멈추므로 나머지 표적의 트랙은 갱신이 끊겨 사라진다.</p>
<p><b>AESA</b>: 빔을 순간적으로 옮길 수 있어 탐색 빔 사이사이에 트랙마다 추적 빔을 보낸다. 탐색을 계속하면서 네 대를 모두 자주 갱신한다.</p>`],
      en: ["How each radar spends its time", `
<p>Four targets approach together from 115–135 km. All three radars measure as precisely and detect as far as on the approaching-target screen; the only difference is how they spend their time.</p>
<p><b>TWS</b> (mechanical, track-while-scan): the antenna keeps sweeping the sector and updates the tracks in each direction as it passes. It tracks all four, but with 4 seconds between updates the errors are large.</p>
<p><b>STT</b> (mechanical, single-target track): once the first track is confirmed, the antenna locks on that target and measures it every 0.1 seconds. That target is tracked most accurately, but search stops, so the other tracks stop updating and disappear.</p>
<p><b>AESA</b>: the beam moves instantly, so it slips a track beam to each track between search beams. It keeps searching and updates all four often.</p>`],
      ja: ["レーダーの時間をどう使い分けるか", `
<p>目標4機が115〜135 km先から一緒に近づく。三つのレーダーの測定精度と探知距離は「接近目標の探知」画面と同じで、違うのは時間の使い方だけだ。</p>
<p><b>TWS</b>（機械走査、捜索中追尾）：アンテナが空域を走査し続け、通るたびにその方向のトラックを更新する。4機すべてを追尾するが、更新間隔が4秒なので誤差が大きい。</p>
<p><b>STT</b>（機械走査、単目標追尾）：最初のトラックが確定するとアンテナをその目標に固定し、0.1秒ごとに測定する。その目標はいちばん正確に追尾するが、捜索を止めるので他の目標のトラックは更新が途切れて消える。</p>
<p><b>AESA</b>：ビームを瞬時に動かせるので、捜索ビームの合間にトラックごとに追尾ビームを送る。捜索を続けながら4機すべてを頻繁に更新する。</p>`],
    },
    {
      key: "timeline",
      ko: ["표적별 측정 시각", `
<p>부채꼴 위의 그래프는 최근 20초 동안 레이더가 각 표적(T1~T4)을 언제 측정했는지 보여 준다. 세로 눈금 하나가 측정 한 번이고, 오른쪽 끝이 지금이다. 표적 이름이 색으로 보이면 그 표적을 추적 중이다.</p>
<p><b>TWS</b>는 네 줄 모두에 4초쯤 간격으로 눈금이 찍힌다. 안테나가 구역을 한 번 쓸 때마다 표적마다 한 번씩 측정하기 때문이다. <b>STT</b>는 고정한 한 줄에만 0.1초마다 찍혀 띠처럼 보이고, 나머지 줄은 비어 있다. <b>AESA</b>는 네 줄 모두에 1초 안팎 간격으로 찍힌다.</p>
<p>같은 20초를 세 레이더가 어떻게 나눠 쓰는지가 이 그래프에 그대로 드러난다. 눈금이 촘촘할수록 칼만 필터가 예측만으로 버티는 시간이 짧아 추적 오차가 작다.</p>`],
      en: ["When each target was measured", `
<p>The chart above each fan shows when the radar measured each target (T1–T4) over the last 20 seconds. Each tick is one measurement, and the right edge is now. A target name drawn in color means that target is being tracked.</p>
<p><b>TWS</b> puts a tick on all four rows about every 4 seconds, because each sweep of the antenna measures each target once. <b>STT</b> ticks only the locked row, every 0.1 seconds, so it reads as a solid band while the other rows stay empty. <b>AESA</b> ticks all four rows about once a second.</p>
<p>The chart shows exactly how the three radars split the same 20 seconds. The denser the ticks, the less time the Kalman filter spends on prediction alone, and the smaller the track error.</p>`],
      ja: ["目標ごとの測定時刻", `
<p>扇形の上のグラフは、直近20秒間にレーダーが各目標（T1〜T4）をいつ測定したかを示す。縦の目盛り1本が測定1回で、右端が現在だ。目標名が色付きならその目標を追尾中だ。</p>
<p><b>TWS</b>は4行すべてに約4秒間隔で目盛りが付く。アンテナが空域を1回走査するたびに各目標を1回ずつ測定するからだ。<b>STT</b>は固定した1行だけに0.1秒ごとに付いて帯のように見え、残りの行は空のままだ。<b>AESA</b>は4行すべてに1秒前後の間隔で付く。</p>
<p>同じ20秒を三つのレーダーがどう使い分けるかがこのグラフにそのまま表れる。目盛りが細かいほどカルマンフィルタが予測だけでしのぐ時間が短く、追尾誤差が小さい。</p>`],
    },
    {
      key: "numbers",
      ko: ["아래 숫자 읽는 법", `
<p>표적 카드(T1~T4)에는 표적까지의 거리와, 추적 중이면 그 트랙의 위치 오차가 나온다. 확정 트랙이 참값에서 2 km 안에 있으면 그 표적을 추적 중으로 본다.</p>
<p><b>지금 추적 중</b>은 추적 중인 표적 수, <b>끝날 때 평균</b>은 회가 끝나는 순간(가장 가까운 표적이 15 km 안으로 들어왔을 때) 추적하던 표적 수의 평균이다.</p>
<p><b>고정 표적 오차 평균</b>은 STT가 고정한 표적을 기준으로 세 레이더의 오차를 비교한 값이다. 가장 가까운 표적이 45 km 안에 있는 구간에서만 계산한다. STT가 그 한 대만큼은 가장 정확하다는 것과, 그 대가로 나머지를 잃는다는 것을 함께 보여 준다.</p>`],
      en: ["Reading the numbers", `
<p>Each target card (T1–T4) shows the range to the target and, if it is being tracked, the track's position error. A target counts as tracked when a confirmed track is within 2 km of its true position.</p>
<p><b>Tracking now</b> is the number of targets being tracked. <b>Avg. at end</b> is the average number tracked when a run ends, that is, when the nearest target comes within 15 km.</p>
<p><b>Locked-target error</b> compares the three radars on the target the STT locked onto, measured only while the nearest target is within 45 km. It shows both that the STT is the most accurate on that one target and what it gives up for it.</p>`],
      ja: ["下の数字の見方", `
<p>目標カード（T1〜T4）には目標までの距離と、追尾中ならそのトラックの位置誤差が出る。確定トラックが真値から2 km以内にあれば、その目標を追尾中とみなす。</p>
<p><b>現在追尾中</b>は追尾している目標の数、<b>終了時の平均</b>は回が終わる瞬間（最も近い目標が15 km以内に入ったとき）に追尾していた目標数の平均だ。</p>
<p><b>固定目標の誤差</b>は、STTが固定した目標を基準に三つのレーダーの誤差を比べた値だ。最も近い目標が45 km以内にある区間だけで測る。STTがその1機だけはいちばん正確なことと、その代わりに残りを失うことを一緒に示す。</p>`],
    },
  ],
};

function renderExplain() {
  const box = document.querySelector(".explain[data-page]");
  if (!box) return;
  const cards = EXPLAIN[box.dataset.page] || [];
  const lang = typeof LANG === "string" && LANG in EXPLAIN_TITLE ? LANG : "en";
  box.innerHTML =
    `<h2>${EXPLAIN_TITLE[lang]}</h2><div class="cards">` +
    cards
      .map((c) => {
        const [title, body] = c[lang] || c.en;
        return `<article class="card" id="explain-${c.key}"><h3>${title}</h3>${body}</article>`;
      })
      .join("") +
    "</div>";
}

// 첫 화면(대시보드)은 지금처럼 창을 꽉 채우고, 설명 카드는 그 아래로 스크롤해서 본다.
function fitDashboard() {
  const main = document.querySelector("main");
  if (!main || !document.querySelector(".explain[data-page]")) return;
  if (innerWidth <= 1000) { main.style.height = ""; return; }   // 좁은 화면은 원래대로 세로로 쌓는다
  const header = document.querySelector("header");
  const footer = document.querySelector("body > footer");
  const used = (header ? header.offsetHeight : 0) + (footer ? footer.offsetHeight : 0);
  main.style.height = Math.max(480, innerHeight - used) + "px";
}

document.head.insertAdjacentHTML(
  "beforeend",
  `<style>
  /* 페이지 자체의 html, body { height: 100% }보다 나중에 읽혀도 이기도록 !important. 몸체가 창 높이에
     묶여 있으면 설명 카드가 그 높이를 차지해 대시보드(main)가 0으로 줄어든다. */
  html:has(.explain), body:has(.explain) { height: auto !important; min-height: 100%; }
  body:has(.explain) { overflow: auto !important; }
  .explain { font-family: system-ui, -apple-system, "Segoe UI", "Noto Sans KR", "Noto Sans JP", sans-serif; grid-column: 1 / -1; padding: 22px 16px 40px; border-top: 1px solid var(--line, #1e3a2c); background: var(--bg, #070b0a); }
  .explain h2 { margin: 0 0 14px; font-size: 13px; letter-spacing: .08em; color: var(--dim, #8aa); font-weight: 600; }
  .explain .cards { display: grid; grid-template-columns: repeat(auto-fill, minmax(340px, 1fr)); gap: 12px; align-items: start; }
  .explain .card { background: var(--panel, #0d1512); border: 1px solid var(--line, #1e3a2c); border-radius: 8px; padding: 14px 16px; line-height: 1.6; font-size: 13px; color: var(--text, #d6e6dc); }
  .explain .card h3 { margin: 0 0 8px; font-size: 14px; }
  .explain .card p { margin: 0 0 8px; }
  .explain .card ol, .explain .card ul { margin: 0 0 8px; padding-left: 20px; }
  .explain .card li { margin-bottom: 4px; }
  .explain .card b { color: #fff; font-weight: 600; }
  header .help { font-size: 12px; color: var(--dim, #8aa); }
  .explain .card:target { outline: 1px solid var(--aesa, #5fb4ff); }
  </style>`,
);

document.addEventListener("DOMContentLoaded", () => {
  renderExplain();
  fitDashboard();
});
addEventListener("resize", fitDashboard);
