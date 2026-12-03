settings.outformat = "svg";

real px = 0.75bp;
unitsize(80px);

pen ink = rgb("231f20");
pen linePen = ink + 0.8px;
pen guidePen = gray(0.45) + 0.6px + linetype(new real[] {4, 3});
pen fillA = rgb("d7e3f4");
pen fillB = palegreen;
pen remainderFill = gray(0.85);

// Frame end times in units of the fixed step
real[] frameEnd = {0, 1.4, 2.3, 4.1, 5.3};

real frameY = 0.7;
real stepY = 0;
real barHeight = 0.32;

path bar(real t0, real t1, real y)
{
  return box((t0, y), (t1, y + barHeight));
}

for (int i = 1; i < frameEnd.length; ++i)
{
  pen f = i % 2 == 1 ? fillA : fillB;
  real t0 = frameEnd[i - 1];
  real t1 = frameEnd[i];
  filldraw(bar(t0, t1, frameY), f, linePen);
  label("frame " + string(i), ((t0 + t1) / 2, frameY + barHeight / 2), ink);

  // A frame takes every step that ends inside it
  int first = floor(t0);
  int last = floor(t1);
  for (int k = first; k < last; ++k)
  {
    filldraw(bar(k, k + 1, stepY), f, linePen);
    label("$\Delta t$", (k + 0.5, stepY + barHeight / 2), ink);
  }

  // What is left over carries into the next frame
  if (t1 > last)
  {
    filldraw(bar(last, t1, stepY - barHeight - 0.08), remainderFill, linePen);
  }

  draw((t1, frameY) -- (t1, stepY - barHeight - 0.08), guidePen);
}

draw((0, frameY) -- (0, stepY - barHeight - 0.08), guidePen);

label("frames", (0, frameY + barHeight / 2), W, ink);
label("steps", (0, stepY + barHeight / 2), W, ink);
label("accumulator", (0, stepY - barHeight / 2 - 0.08), W, ink);
